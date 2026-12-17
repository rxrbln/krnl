// AMD Radeon GCN (GFX6 SI / GFX7 CIK / GFX8 VI) shader IR compiler for gpu::pipe
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The IR is selected into machine instructions on virtual registers: one VGPR per IR vec4 component, SGPRs for
// uniform values, masks and descriptors. Liveness on the logical CFG of the structured IR gives each register an
// interval in program order, a linear scan assigns them and spills VGPRs to scratch, SGPRs to VGPR lanes, and
// reloads descriptors. Encoding relaxes branches whose offsets leave the 16-bit range into long jumps.

#include "drivers/amd-gcn/gcn_internal.h"

namespace fb::gcn {

namespace {

namespace S = gpu::shader;
using gpu::Vec;

constexpr uint32_t kMaxPipeCbufs = gpu::pipe::kMaxCbufs; // V#s in the stage's table (si_set_constant_buffer slots)
constexpr uint32_t kNone = 0xffffffffu;

// Hardware operand codes
constexpr uint32_t kVcc = 106u, kM0 = 124u, kExec = 126u, kLitCode = 255u;
constexpr uint32_t kInl0 = 128u, kInlF1 = 242u;
// Inline integer constant operand for -16..64
constexpr uint32_t inline_int(int32_t v) { return static_cast<uint32_t>(v >= 0 ? 128 + v : 192 - v); }

uint32_t f32_bits(float f) {
    uint32_t u = 0;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

// Inline constant code of a 32-bit value, kNone when it needs a literal
uint32_t inline_code(uint32_t b) {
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
TexGeom tex_geom(S::TexTarget t, bool ms = false) {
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
};
const VDesc& vdesc(VOp op) { return kVOps[static_cast<uint8_t>(op)]; }

// Compare with swapped operands (lt <-> gt, le <-> ge)
VOp swap_cmp(VOp op) {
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
Opd R(uint32_t v, uint8_t off = 0) { return {Opd::kReg, off, 0, v}; }
Opd H(uint32_t code) { return {Opd::kHw, 0, 0, code}; }
Opd L(uint32_t bits) { return {Opd::kLit, 0, 0, bits}; }
bool same(const Opd& a, const Opd& b) { return a.k == b.k && a.v == b.v && a.off == b.off; }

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

    bool vi() const { return gen == GcnGen::kVi; }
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
    // Emit: the outputs of lanes below gs_max_vertices go to the stream's GSVS ring at dword (k * max + count) of
    // each output component k, in a V# swizzled across the lanes (radeonsi), then GS EMIT; EndPrim: GS CUT; the
    // stream in bits 8-9 of the message
    bool gs_emit(bool emit, uint8_t stream) {
        if (stream >= S::kMaxVertexStreams || r_cnt[stream] == kNone) return false;
        if (!emit) return gs_msg(static_cast<uint16_t>(kMsgGsCut | stream << 8)), true;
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
        sopp(kPWait, 0x0F70u); // vmcnt(0): the vertex is in the ring when the VGT counts it
        gs_msg(static_cast<uint16_t>(kMsgGsEmit | stream << 8));
        sop1(kSMovB64, H(kExec), save);
        valu(VOp::kAddI, R(cnt), H(128u + 1u), R(cnt));
        return true;
    }

    bool emit_inst(const S::Inst& ins);
    bool emit_inst1(const S::Inst& ins);
    bool emit_alu(const S::Inst& ins);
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

// --- storage buffers and shared memory ---

// Dword c at s0.x + 4c of storage buffer `unit` or shared memory; unaligned or out-of-range dwords read 0 and are not
// written (gpu::sw compute). Buffers: unaligned lanes move past the V# range (num_records = size & ~3), which drops
// the access; atomics also mask their result. Shared memory: EXEC holds the lanes inside for each dword.
// Graphics stages: kGcnGfxSbufs V#s in the table at the address in the texture table; fragment shaders store and add
// only for the live pixels, not the helper lanes (r_live, as ACO's exact mode)
bool Cg::emit_mem(const S::Inst& ins) {
    const S::Op op = ins.op;
    if (!cs && (op == S::Op::kLdS || op == S::Op::kStS || op == S::Op::kAtomS || (op == S::Op::kBarrier && !tcs)))
        return false;
    if (op == S::Op::kLdImg || op == S::Op::kStImg || op == S::Op::kAtomImg) return emit_img(ins);
    if (op == S::Op::kBarrier || op == S::Op::kMemBar) {
        sopp(kPWait, 0x0070u); // vmcnt(0) lgkmcnt(0)
        if (op == S::Op::kBarrier) {
            sopp(kPBarrier);
        } else { // L1 invalidate: buffer_wbinvl1 (SI), buffer_wbinvl1_vol (CIK / VI)
            MInst m;
            m.k = Mk::kMubuf, m.op = gen == GcnGen::kSi ? 0x71u : gen == GcnGen::kCik ? 0x70u : 0x3Fu;
            put(m);
        }
        return true;
    }
    const bool glob = op == S::Op::kLdG || op == S::Op::kStG || op == S::Op::kAtomG;
    const bool atom = op == S::Op::kAtomG || op == S::Op::kAtomS, store = op == S::Op::kStG || op == S::Op::kStS;
    const bool cx = atom && ins.atom == S::AtomOp::kCmpXchg;
    if ((glob && ins.unit >= gpu::pipe::kMaxStorageBufs) || static_cast<uint8_t>(ins.atom) > 9u) return false;
    if (!cs && ins.unit >= kGcnGfxSbufs) return false;
    const uint8_t mask = atom ? 1u : ins.dst.mask & 0xFu;
    const bool result = !store && ins.dst.file != S::File::kNone;
    if (atom && result && (ins.dst.mask & ~1u)) return false;
    auto src = [&](uint8_t i, uint8_t c) { return vgpr(fetch(ins.src[i], S::swz_comp(ins.src[i].swizzle, c), false)); };
    const Opd a = src(0, 0);
    Opd val[4], cmp, res[4];
    for (uint8_t c = 0; c < 4; ++c)
        if ((store || atom) && (mask >> c & 1u)) val[c] = src(1, c);
    if (cx) cmp = src(2, 0);
    if (result && !plan_dst(ins.dst, Haz::kNone)) return false;
    Opd helpers; // the wave's EXEC while a fragment shader's memory write runs without its helper lanes
    meta.writes_mem |= store || atom;
    if (fs && (store || atom)) {
        helpers = R(vreg(Rc::kS, 2, 2));
        sop1(kSMovB64, helpers, H(kExec));
        sop2(kSAndB64, H(kExec), H(kExec), R(r_live));
    }
    const Opd lo = tv(), al = R(vreg(Rc::kS, 2, 2));
    valu(VOp::kAnd, lo, L(3u), a);
    valu(VOp::kCmpEqU, al, H(kInl0), lo);
    if (glob) {
        const Opd desc = sbuf_desc(ins.unit);
        Opd in = al;
        if (atom) {
            const Opd lt = R(vreg(Rc::kS, 2, 2));
            in = R(vreg(Rc::kS, 2, 2));
            valu(VOp::kCmpGtU, lt, R(desc.v, 2), a); // a < num_records
            sop2(kSAndB64, in, al, lt);
        }
        const Opd sel = tv();
        valu(VOp::kCndmask, sel, L(0xFFFFFFF0u), a, in);
        if (atom) {
            const Opd g = R(vreg(Rc::kV, cx ? 2 : 1, 1)); // returns the old value in its first register
            copy(R(g.v, 0), val[0]);
            if (cx) copy(R(g.v, 1), cmp);
            MInst m;
            m.k = Mk::kMubuf, m.op = sop(kBufAtom[static_cast<uint8_t>(ins.atom)]), m.d = g, m.s[1] = sel, m.s[2] = desc;
            m.s[3] = H(kInl0), m.fl = kFOffen | kFAtom | kFDefReads;
            put(m);
            wait_vm();
            res[0] = tv();
            valu(VOp::kCndmask, res[0], H(kInl0), R(g.v, 0), in);
        } else {
            for (uint8_t c = 0; c < 4; ++c) {
                if (!(mask >> c & 1u)) continue;
                if (!store) res[c] = tv();
                mubuf(store ? kBufStore1 : kBufLoad1, store ? val[c] : res[c], sel, desc, H(kInl0), 4u * c,
                      static_cast<uint16_t>(kFOffen | (store ? kFStore : 0)));
            }
            if (!store) wait_vm();
        }
    } else {
        const uint32_t s4 = ir.shared_bytes & ~3u;
        meta.lds_bytes = (ir.shared_bytes + 3u) & ~3u;
        Opd ac[4], in[4], raw[4];
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(mask >> c & 1u)) continue;
            ac[c] = a;
            if (c) ac[c] = tv(), valu(VOp::kAddI, ac[c], L(4u * c), a);
            const Opd lt = R(vreg(Rc::kS, 2, 2));
            in[c] = R(vreg(Rc::kS, 2, 2));
            valu(VOp::kCmpGtU, lt, L(s4), ac[c]);
            sop2(kSAndB64, in[c], al, lt);
        }
        // each dword with the lanes it is inside of
        const Opd save = R(vreg(Rc::kS, 2, 2));
        sop1(kSMovB64, save, H(kExec));
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(mask >> c & 1u)) continue;
            sop2(kSAndB64, H(kExec), save, in[c]);
            MInst m;
            m.k = Mk::kDs, m.s[0] = ac[c], m.fl = kFEarly;
            if (store) {
                m.op = kDsWrite, m.s[1] = val[c];
            } else {
                raw[c] = tv(), m.d = raw[c];
                m.op = atom ? kDsAtom[static_cast<uint8_t>(ins.atom)] : kDsRead;
                if (atom) m.s[1] = cx ? cmp : val[0], m.s[2] = cx ? val[0] : Opd{}; // ds_cmpst: DATA0 compare, DATA1 new
            }
            put(m);
        }
        sop1(kSMovB64, H(kExec), save);
        if (!store) {
            wait_lgkm();
            for (uint8_t c = 0; c < 4; ++c)
                if (mask >> c & 1u) res[c] = tv(), valu(VOp::kCndmask, res[c], H(kInl0), raw[c], in[c]);
        }
    }
    if (helpers.k != Opd::kNo) sop1(kSMovB64, H(kExec), helpers);
    if (result) {
        for (uint8_t c = 0; c < 4; ++c)
            if ((ins.dst.mask >> c & 1u) && res[c].k != Opd::kNo) write(c, res[c], false);
        commit_dst(ins.dst);
    }
    return ok;
}

// Storage image texel (x, y, layer / slice per target): MIMG with the entry's T#, or at (x << shift) + y * pitch +
// z * slice of its format V#; EXEC holds the lanes inside the level, others read 0 and do not write (gpu::sw
// compute); atomics only on 32-bit integer texels
bool Cg::emit_img(const S::Inst& ins) {
    const S::Op op = ins.op;
    uint32_t e = 0;
    while (e < ir.images.size() && ir.images[e].unit != ins.unit) ++e;
    if (e >= ir.images.size() || e >= kGcnMaxImages || static_cast<uint8_t>(ins.atom) > 9u) return false;
    const bool atom = op == S::Op::kAtomImg, store = op == S::Op::kStImg;
    const bool cx = atom && ins.atom == S::AtomOp::kCmpXchg;
    meta.writes_mem |= store || atom;
    const bool result = !store && ins.dst.file != S::File::kNone;
    if (atom && result && (ins.dst.mask & ~1u)) return false;
    uint8_t yc = 0xFF, zc = 0xFF; // coordinate components of y and of the layer / slice
    switch (ins.target) {
        case S::TexTarget::k1D: case S::TexTarget::kBuffer: break;
        case S::TexTarget::k1DArray: zc = 1; break;
        case S::TexTarget::k2D: yc = 1; break;
        case S::TexTarget::k2DArray: case S::TexTarget::k3D: yc = 1, zc = 2; break;
        default: return false;
    }
    auto src = [&](uint8_t i, uint8_t c) { return vgpr(fetch(ins.src[i], S::swz_comp(ins.src[i].swizzle, c), false)); };
    const Opd x = src(0, 0), y = yc != 0xFF ? src(0, yc) : Opd{}, z = zc != 0xFF ? src(0, zc) : Opd{};
    Opd val[4], cmp;
    for (uint8_t c = 0; c < (store ? 4 : atom ? 1 : 0); ++c) val[c] = src(1, c);
    if (cx) cmp = src(2, 0);
    if (result && !plan_dst(ins.dst, Haz::kNone)) return false;
    const Opd desc = img_desc(e), geo = img_geo(e);
    // lanes inside: x < w, y < h, z < d (and atomics allowed)
    Opd in = R(vreg(Rc::kS, 2, 2));
    valu(VOp::kCmpGtU, in, R(geo.v, 0), x);
    const Opd dims[2] = {y, z};
    for (uint8_t k = 0; k < 2; ++k) {
        if (dims[k].k == Opd::kNo) continue;
        const Opd lt = R(vreg(Rc::kS, 2, 2)), both = R(vreg(Rc::kS, 2, 2));
        valu(VOp::kCmpGtU, lt, R(geo.v, 1u + k), dims[k]);
        sop2(kSAndB64, both, in, lt);
        in = both;
    }
    if (atom) {
        const Opd ok32 = R(vreg(Rc::kS, 2, 2)), both = R(vreg(Rc::kS, 2, 2));
        // exchanges also on 32-bit float texels (kPipeFeat2FloatExchange), the bits moved as they are
        if (ins.atom == S::AtomOp::kXchg) valu(VOp::kCmpNeU, ok32, R(geo.v, 6), vgpr(H(kInl0)));
        else valu(VOp::kCmpEqU, ok32, R(geo.v, 6), vgpr(H(128u + 1u)));
        sop2(kSAndB64, both, in, ok32);
        in = both;
    }
    if (fs && (store || atom)) { // the live pixels only, not the helper lanes
        const Opd both = R(vreg(Rc::kS, 2, 2));
        sop2(kSAndB64, both, in, R(r_live));
        in = both;
    }
    // the T# lanes and the V# lanes
    const Opd tm = R(vreg(Rc::kS, 2, 2)), in_t = R(vreg(Rc::kS, 2, 2)), in_b = R(vreg(Rc::kS, 2, 2));
    valu(VOp::kCmpNeU, tm, R(geo.v, 7), vgpr(H(kInl0)));
    sop2(kSAndB64, in_t, in, tm);
    sop2(kSAndn2B64, in_b, in, tm);
    Opd crd[3] = {x};
    uint32_t nc = 1;
    if (y.k != Opd::kNo) crd[nc++] = y;
    if (z.k != Opd::kNo) crd[nc++] = z;
    const Opd addr = collect(crd, nc);
    Opd off = tv();
    valu(VOp::kLshlrev, off, R(geo.v, 5), x);
    for (uint8_t k = 0; k < 2; ++k) {
        if (dims[k].k == Opd::kNo) continue;
        const Opd p = tv(), sum = tv();
        valu(VOp::kMulLoU, p, R(geo.v, 3u + k), dims[k]);
        valu(VOp::kAddI, sum, off, p);
        off = sum;
    }
    const Opd g = R(vreg(Rc::kV, store ? 4 : cx ? 2 : 1, 1));
    const Opd raw = store || atom ? g : R(vreg(Rc::kV, 4, 1)), rt = store || atom ? g : R(vreg(Rc::kV, 4, 1));
    if (store)
        for (uint8_t c = 0; c < 4; ++c) copy(R(g.v, c), val[c]);
    if (atom) {
        copy(R(g.v, 0), val[0]);
        if (cx) copy(R(g.v, 1), cmp);
    }
    const Opd save = R(vreg(Rc::kS, 2, 2));
    sop1(kSMovB64, save, H(kExec));
    // MIMG on the T# lanes (DA: the layer of arrays and the slice of 3D, a 2D_ARRAY on GFX6-8 as radeonsi)
    sop2(kSAndB64, H(kExec), save, in_t);
    {
        MInst m;
        m.k = Mk::kMimg, m.s[0] = addr, m.s[1] = desc, m.a = store ? 0xF : atom ? (cx ? 0x3 : 0x1) : 0xF;
        m.fl = static_cast<uint16_t>(kFUnorm | (zc != 0xFF ? kFDa : 0));
        if (store) m.op = kImgStore, m.s[3] = g, m.fl |= kFStore;
        else if (atom) m.op = sop(kImgAtom[static_cast<uint8_t>(ins.atom)]), m.d = g, m.fl |= kFAtom | kFDefReads;
        else m.op = kImgLoad, m.d = rt, m.fl |= kFEarly;
        put(m);
    }
    // MUBUF on the V# lanes
    sop2(kSAndB64, H(kExec), save, in_b);
    if (atom) {
        MInst m;
        m.k = Mk::kMubuf, m.op = sop(kBufAtom[static_cast<uint8_t>(ins.atom)]), m.d = g, m.s[1] = off, m.s[2] = desc;
        m.s[3] = H(kInl0), m.fl = kFOffen | kFAtom | kFDefReads;
        put(m);
    } else {
        mubuf(store ? kBufStoreFmt4 : kBufLoadFmt4, raw, off, desc, H(kInl0), 0,
              static_cast<uint16_t>(kFOffen | (store ? kFStore : 0)));
    }
    sop1(kSMovB64, H(kExec), save);
    if (result) {
        wait_vm();
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(ins.dst.mask >> c & 1u)) continue;
            const Opd r = tv();
            if (atom) {
                valu(VOp::kCndmask, r, H(kInl0), R(raw.v, c), in);
            } else {
                const Opd b = tv();
                valu(VOp::kCndmask, b, H(kInl0), R(raw.v, c), in_b);
                valu(VOp::kCndmask, r, b, R(rt.v, c), in_t);
            }
            write(c, r, false);
        }
        commit_dst(ins.dst);
    }
    return ok;
}

// --- control flow ---

// Masks for the code after a structured CF instruction: EXEC & s_run, inside a loop & active & ~cont
void restrict_exec(Cg& g) {
    g.sop2(kSAndB64, H(kExec), H(kExec), R(g.r_run));
    if (!g.loops.empty()) {
        const LoopFrame& lf = g.loops.back();
        g.sop2(kSAndB64, H(kExec), H(kExec), R(lf.active));
        g.sop2(kSAndn2B64, H(kExec), H(kExec), R(lf.cont));
    }
}

Opd cond_vcc(Cg& g, const S::Src& s) {
    const Opd x = g.fetch(s, S::swz_comp(s.swizzle, 0), false);
    g.valu(VOp::kCmpNeU, H(kVcc), H(kInl0), x); // VCC = s0.x != 0
    return H(kVcc);
}

bool Cg::emit_cf(const S::Inst& ins) {
    switch (ins.op) {
        case S::Op::kIf: {
            cond_vcc(*this, ins.src[0]);
            IfFrame f{vreg(Rc::kS, 2, 2, kRegSpill), cur_blk(), kNone, false};
            sop1(kSMovB64, R(f.save), H(kExec));
            sop2(kSAndB64, H(kExec), H(kExec), H(kVcc));
            const uint32_t b = new_block();
            edge(f.head_blk, b);
            return ifs.push(f);
        }
        case S::Op::kElse: {
            if (ifs.empty() || ifs.back().has_else) return false;
            IfFrame& f = ifs.back();
            f.then_end = cur_blk();
            f.has_else = true;
            const uint32_t b = new_block();
            edge(f.head_blk, b);
            sop2(kSXorB64, H(kExec), H(kExec), R(f.save));
            restrict_exec(*this);
            return true;
        }
        case S::Op::kEndIf: {
            if (ifs.empty()) return false;
            const IfFrame f = ifs.back();
            ifs.pop();
            const uint32_t last = cur_blk();
            const uint32_t b = new_block();
            edge(last, b);
            if (f.has_else) edge(f.then_end, b);
            else edge(f.head_blk, b);
            sop2(kSAndB64, H(kExec), R(f.save), R(r_run));
            if (!loops.empty()) {
                const LoopFrame& lf = loops.back();
                sop2(kSAndB64, H(kExec), H(kExec), R(lf.active));
                sop2(kSAndn2B64, H(kExec), H(kExec), R(lf.cont));
            }
            return true;
        }
        case S::Op::kLoop: {
            LoopFrame lf{};
            lf.saved = vreg(Rc::kS, 2, 2, kRegSpill);
            lf.active = vreg(Rc::kS, 2, 2, kRegSpill);
            lf.cont = vreg(Rc::kS, 2, 2, kRegSpill);
            sop1(kSMovB64, R(lf.saved), H(kExec));
            sop1(kSMovB64, R(lf.active), H(kExec));
            sop1(kSMovB64, R(lf.cont), H(kInl0));
            const uint32_t pre = cur_blk();
            lf.header_blk = new_block();
            edge(pre, lf.header_blk);
            lf.header_label = new_label();
            lf.exit_label = new_label();
            place_label(lf.header_label);
            branch(kPExecz, lf.exit_label);
            const uint32_t body = new_block();
            edge(lf.header_blk, body);
            lf.brk_first = static_cast<uint32_t>(brk.size());
            cont_first.push(static_cast<uint32_t>(cont.size()));
            return loops.push(lf);
        }
        case S::Op::kBreak: {
            if (loops.empty()) return false;
            const LoopFrame& lf = loops.back();
            sop2(kSAndn2B64, R(lf.active), R(lf.active), H(kExec));
            sop1(kSMovB64, H(kExec), H(kInl0));
            brk.push(cur_blk());
            new_block(); // no logical predecessor
            return true;
        }
        case S::Op::kCont: {
            if (loops.empty()) return false;
            const LoopFrame& lf = loops.back();
            sop2(kSOrB64, R(lf.cont), R(lf.cont), H(kExec));
            sop1(kSMovB64, H(kExec), H(kInl0));
            cont.push(cur_blk());
            new_block();
            return true;
        }
        case S::Op::kEndLoop: {
            if (loops.empty()) return false;
            const LoopFrame lf = loops.back();
            loops.pop();
            const uint32_t body_end = cur_blk();
            const uint32_t latch = new_block();
            edge(body_end, latch);
            for (uint32_t i = cont_first.back(); i < cont.size(); ++i) edge(cont[i], latch);
            cont.resize(cont_first.back());
            cont_first.pop();
            sop2(kSOrB64, H(kExec), H(kExec), R(lf.cont));
            sop2(kSAndB64, H(kExec), H(kExec), R(lf.active));
            sop2(kSAndB64, H(kExec), H(kExec), R(r_run));
            sop1(kSMovB64, R(lf.cont), H(kInl0));
            branch(kPBranch, lf.header_label);
            edge(latch, lf.header_blk);
            const uint32_t exit = new_block();
            place_label(lf.exit_label);
            edge(lf.header_blk, exit);
            for (uint32_t i = lf.brk_first; i < brk.size(); ++i) edge(brk[i], exit);
            brk.resize(lf.brk_first);
            sop2(kSAndB64, H(kExec), R(lf.saved), R(r_run));
            if (!loops.empty()) {
                const LoopFrame& o = loops.back();
                sop2(kSAndB64, H(kExec), H(kExec), R(o.active));
                sop2(kSAndn2B64, H(kExec), H(kExec), R(o.cont));
            }
            return true;
        }
        case S::Op::kRet: {
            has_kill_or_ret = true;
            sop2(kSAndn2B64, R(r_run), R(r_run), H(kExec));
            sop1(kSMovB64, H(kExec), H(kInl0));
            rets.push(cur_blk());
            new_block();
            return true;
        }
        case S::Op::kKill: {
            if (!fs) return false;
            meta.uses_kill = true;
            has_kill_or_ret = true;
            if (ins.src[0].file == S::File::kNone) {
                sop2(kSAndn2B64, R(r_live), R(r_live), H(kExec));
                sop2(kSAndn2B64, R(r_run), R(r_run), H(kExec));
                sop1(kSMovB64, H(kExec), H(kInl0));
            } else {
                cond_vcc(*this, ins.src[0]);
                sop2(kSAndn2B64, H(kExec), H(kExec), H(kVcc));
                sop2(kSAndn2B64, R(r_live), R(r_live), H(kVcc));
                sop2(kSAndn2B64, R(r_run), R(r_run), H(kVcc));
            }
            return true;
        }
        default:
            return false;
    }
}

// --- component-wise ALU ---
bool Cg::emit_alu(const S::Inst& ins) {
    const S::OpInfo& info = S::op_info(ins.op);
    const bool fl = info.cls == S::OpClass::kF;
    const S::Dst& d = ins.dst;
    // Mov and Sel (OpClass kAny) take float modifiers like the IR interpreter
    const bool fm = fl || ins.op == S::Op::kMov || ins.op == S::Op::kSel;
    Opd op[4][3];
    const bool dot = ins.op == S::Op::kDp2 || ins.op == S::Op::kDp3 || ins.op == S::Op::kDp4;
    const uint8_t ndp = ins.op == S::Op::kDp2 ? 2 : ins.op == S::Op::kDp3 ? 3 : 4;
    for (uint8_t c = 0; c < 4; ++c) {
        comp_first[c] = static_cast<uint32_t>(src_regs.size());
        if (!dot && !((d.mask >> c) & 1u)) continue;
        if (dot && c >= ndp) continue;
        for (uint8_t k = 0; k < info.srcs; ++k)
            op[c][k] = fetch(ins.src[k], S::swz_comp(ins.src[k].swizzle, c), fm);
    }
    comp_first[4] = static_cast<uint32_t>(src_regs.size());
    // every component's sequence writes its destination last
    if (!ok || !plan_dst(d, dot ? Haz::kNone : Haz::kLater)) return false;
    const bool sat = d.sat && (fl || ins.op == S::Op::kMov || ins.op == S::Op::kSel);
    if (dot) {
        Opd acc = tv();
        valu(VOp::kMulF, acc, op[0][0], op[0][1]);
        for (uint8_t k = 1; k < ndp; ++k) {
            const Opd n = tv();
            valu(VOp::kMadF, n, op[k][0], op[k][1], acc);
            acc = n;
        }
        for (uint8_t c = 0; c < 4; ++c)
            if ((d.mask >> c) & 1u) write(c, acc, sat);
        commit_dst(d);
        return ok;
    }
    for (uint8_t k = 0; k < 4; ++k) {
        const uint8_t c = dp.order[k];
        if (!((d.mask >> c) & 1u)) continue;
        const Opd D = dp.target[c];
        const Opd a = op[c][0], b = op[c][1], e = op[c][2];
        switch (ins.op) {
            case S::Op::kMov:
                if (regs[D.v].rc == Rc::kS) { // uniform: imm, constant or uniform temp
                    if (a.mods || sat) return false;
                    copy(D, a);
                } else {
                    write(c, a, sat);
                }
                break;
            case S::Op::kSel: {
                if (a.k == Opd::kLit) { // constant condition
                    write(c, a.v ? b : e, sat);
                    break;
                }
                const Opd cnd = R(vreg(Rc::kS, 2, 2));
                valu(VOp::kCmpNeU, cnd, H(kInl0), plain(a));
                if (sat) {
                    const Opd t = tv();
                    valu(VOp::kCndmask, t, e, b, cnd);
                    write(c, t, true);
                } else {
                    valu(VOp::kCndmask, D, e, b, cnd);
                }
                break;
            }
            case S::Op::kAdd: valu(VOp::kAddF, D, a, b, {}, sat); break;
            case S::Op::kMul: valu(VOp::kMulF, D, a, b, {}, sat); break;
            case S::Op::kMin: valu(VOp::kMinF, D, a, b, {}, sat); break;
            case S::Op::kMax: valu(VOp::kMaxF, D, a, b, {}, sat); break;
            case S::Op::kMad: valu(VOp::kMadF, D, a, b, e, sat); break;
            case S::Op::kDiv: {
                const Opd r = tv();
                valu(VOp::kRcp, r, b);
                valu(VOp::kMulF, D, a, r, {}, sat);
                break;
            }
            case S::Op::kPow: { // exp2(b * log2(a))
                const Opd l = tv(), m = tv();
                valu(VOp::kLog, l, a);
                valu(VOp::kMulF, m, l, b);
                valu(VOp::kExp, D, m, {}, {}, sat);
                break;
            }
            case S::Op::kRcp:   valu(VOp::kRcp, D, a, {}, {}, sat); break;
            case S::Op::kRsq:   valu(VOp::kRsq, D, a, {}, {}, sat); break;
            case S::Op::kSqrt:  valu(VOp::kSqrt, D, a, {}, {}, sat); break;
            case S::Op::kExp2:  valu(VOp::kExp, D, a, {}, {}, sat); break;
            case S::Op::kLog2:  valu(VOp::kLog, D, a, {}, {}, sat); break;
            case S::Op::kFloor: valu(VOp::kFloor, D, a, {}, {}, sat); break;
            case S::Op::kCeil:  valu(VOp::kCeil, D, a, {}, {}, sat); break;
            case S::Op::kFract: valu(VOp::kFract, D, a, {}, {}, sat); break;
            case S::Op::kTrunc: valu(VOp::kTrunc, D, a, {}, {}, sat); break;
            case S::Op::kRound: valu(VOp::kRndne, D, a, {}, {}, sat); break;
            case S::Op::kSin:
            case S::Op::kCos: { // v_sin/v_cos take turns: radians / 2pi
                const Opd t = tv();
                valu(VOp::kMulF, t, a, L(f32_bits(0.15915494309189535f)));
                valu(ins.op == S::Op::kSin ? VOp::kSin : VOp::kCos, D, t, {}, {}, sat);
                break;
            }
            case S::Op::kSign: { // (x > 0) - (x < 0)
                const Opd p = tv(), n = tv(), cp = R(vreg(Rc::kS, 2, 2)), cn = R(vreg(Rc::kS, 2, 2));
                valu(VOp::kCmpGtF, cp, a, H(kInl0));
                valu(VOp::kCndmask, p, H(kInl0), H(kInlF1), cp);
                valu(VOp::kCmpLtF, cn, a, H(kInl0));
                valu(VOp::kCndmask, n, H(kInl0), H(kInlF1), cn);
                valu(VOp::kSubF, D, p, n, {}, sat);
                break;
            }
            case S::Op::kDdx:
            case S::Op::kDdy: {
                if (!fs) return false;
                quad_diff(D, a, ins.op == S::Op::kDdx, sat);
                break;
            }
            case S::Op::kSlt: case S::Op::kSle: case S::Op::kSeq: case S::Op::kSne: case S::Op::kSge:
            case S::Op::kSgt: case S::Op::kILt: case S::Op::kIGe: case S::Op::kIEq: case S::Op::kINe:
            case S::Op::kULt: case S::Op::kUGe: {
                VOp cmp = VOp::kCmpLtF;
                switch (ins.op) {
                    case S::Op::kSlt: cmp = VOp::kCmpLtF; break;
                    case S::Op::kSeq: cmp = VOp::kCmpEqF; break;
                    case S::Op::kSle: cmp = VOp::kCmpLeF; break;
                    case S::Op::kSgt: cmp = VOp::kCmpGtF; break;
                    case S::Op::kSne: cmp = VOp::kCmpNeqF; break;
                    case S::Op::kSge: cmp = VOp::kCmpGeF; break;
                    case S::Op::kILt: cmp = VOp::kCmpLtI; break;
                    case S::Op::kIEq: cmp = VOp::kCmpEqI; break;
                    case S::Op::kINe: cmp = VOp::kCmpNeI; break;
                    case S::Op::kIGe: cmp = VOp::kCmpGeI; break;
                    case S::Op::kULt: cmp = VOp::kCmpLtU; break;
                    default:          cmp = VOp::kCmpGeU; break;
                }
                const Opd cnd = R(vreg(Rc::kS, 2, 2));
                valu(cmp, cnd, a, b);
                valu(VOp::kCndmask, D, H(kInl0), H(193u), cnd); // -1 = true
                break;
            }
            case S::Op::kIAdd: valu(VOp::kAddI, D, a, b); break;
            case S::Op::kISub: valu(VOp::kSubI, D, a, b); break;
            case S::Op::kIMul: valu(VOp::kMulLoU, D, a, b); break;
            case S::Op::kIMin: valu(VOp::kMinI, D, a, b); break;
            case S::Op::kIMax: valu(VOp::kMaxI, D, a, b); break;
            case S::Op::kUMin: valu(VOp::kMinU, D, a, b); break;
            case S::Op::kUMax: valu(VOp::kMaxU, D, a, b); break;
            case S::Op::kShl:  valu(VOp::kLshlrev, D, b, vgpr(a)); break;
            case S::Op::kIShr: valu(VOp::kAshrrev, D, b, vgpr(a)); break;
            case S::Op::kUShr: valu(VOp::kLshrrev, D, b, vgpr(a)); break;
            case S::Op::kAnd:  valu(VOp::kAnd, D, a, b); break;
            case S::Op::kOr:   valu(VOp::kOr, D, a, b); break;
            case S::Op::kXor:  valu(VOp::kXor, D, a, b); break;
            case S::Op::kINeg: valu(VOp::kSubI, D, H(kInl0), vgpr(a)); break;
            case S::Op::kVoteAny: { // the lanes of exec with a != 0, as a uniform bool from either half of the mask
                const Opd cnd = R(vreg(Rc::kS, 2, 2)), m = R(vreg(Rc::kS, 2, 2)), lo = R(vreg(Rc::kS, 2, 2)),
                          hi = R(vreg(Rc::kS, 2, 2)), any = R(vreg(Rc::kS, 2, 2));
                valu(VOp::kCmpNeU, cnd, a, vgpr(H(kInl0)));
                sop2(kSAndB64, m, cnd, H(kExec));
                valu(VOp::kCmpNeU, lo, R(m.v, 0), vgpr(H(kInl0)));
                valu(VOp::kCmpNeU, hi, R(m.v, 1), vgpr(H(kInl0)));
                sop2(kSOrB64, any, lo, hi);
                valu(VOp::kCndmask, D, H(kInl0), H(193u), any);
                break;
            }
            case S::Op::kIAbs: {
                const Opd n = tv();
                valu(VOp::kSubI, n, H(kInl0), vgpr(a));
                valu(VOp::kMaxI, D, a, n);
                break;
            }
            case S::Op::kNot: valu(VOp::kNot, D, a); break;
            case S::Op::kI2F: valu(VOp::kCvtF32I32, D, a, {}, {}, sat); break;
            case S::Op::kU2F: valu(VOp::kCvtF32U32, D, a, {}, {}, sat); break;
            case S::Op::kF2I: valu(VOp::kCvtI32F32, D, a); break;
            case S::Op::kF2U: valu(VOp::kCvtU32F32, D, a); break;
            case S::Op::kIDiv:
            case S::Op::kUDiv:
            case S::Op::kIMod:
            case S::Op::kUMod: {
                const bool sgn = ins.op == S::Op::kIDiv || ins.op == S::Op::kIMod;
                const bool mod = ins.op == S::Op::kIMod || ins.op == S::Op::kUMod;
                const Opd va = vgpr(a), vb = vgpr(b);
                Opd ua = va, ub = vb;
                if (sgn) {
                    const Opd na = tv(), nb = tv();
                    ua = tv(), ub = tv();
                    valu(VOp::kSubI, na, H(kInl0), va);
                    valu(VOp::kMaxI, ua, va, na);
                    valu(VOp::kSubI, nb, H(kInl0), vb);
                    valu(VOp::kMaxI, ub, vb, nb);
                }
                // q = u32(f32(ua) * rcp(f32(ub))), refined by one step down and one up
                const Opd fb = tv(), rb = tv(), fa = tv(), qa = tv(), q0 = tv();
                valu(VOp::kCvtF32U32, fb, ub);
                valu(VOp::kRcp, rb, fb);
                valu(VOp::kCvtF32U32, fa, ua);
                valu(VOp::kMulF, qa, fa, rb);
                valu(VOp::kCvtU32F32, q0, qa);
                const Opd p0 = tv(), c1 = R(vreg(Rc::kS, 2, 2)), qm = tv(), q1 = tv(), pm = tv(), p1 = tv();
                valu(VOp::kMulLoU, p0, q0, ub);
                valu(VOp::kCmpGtU, c1, p0, ua);
                valu(VOp::kSubrevI, qm, H(129u), q0); // q - 1
                valu(VOp::kCndmask, q1, q0, qm, c1);
                valu(VOp::kSubI, pm, p0, ub);
                valu(VOp::kCndmask, p1, p0, pm, c1);
                const Opd r0 = tv(), c2 = R(vreg(Rc::kS, 2, 2)), qp = tv(), q2 = tv(), rm = tv(), r1 = tv();
                valu(VOp::kSubI, r0, ua, p1);
                valu(VOp::kCmpGeU, c2, r0, ub);
                valu(VOp::kAddI, qp, H(129u), q1);
                valu(VOp::kCndmask, q2, q1, qp, c2);
                valu(VOp::kSubI, rm, r0, ub);
                valu(VOp::kCndmask, r1, r0, rm, c2);
                Opd res = mod ? r1 : q2;
                if (sgn) { // negative when the dividend (mod) or the operand signs differ (div)
                    Opd sgnv = va;
                    if (!mod) {
                        sgnv = tv();
                        valu(VOp::kXor, sgnv, va, vb);
                    }
                    const Opd c3 = R(vreg(Rc::kS, 2, 2)), nr = tv(), sr = tv();
                    valu(VOp::kCmpLtI, c3, sgnv, H(kInl0));
                    valu(VOp::kSubI, nr, H(kInl0), res);
                    valu(VOp::kCndmask, sr, res, nr, c3);
                    res = sr;
                }
                const Opd cz = R(vreg(Rc::kS, 2, 2)); // x / 0 = 0
                valu(VOp::kCmpEqU, cz, H(kInl0), vb);
                valu(VOp::kCndmask, D, res, H(kInl0), cz);
                break;
            }
            default:
                return false;
        }
    }
    commit_dst(d);
    return ok;
}

// IMAGE_SAMPLE*_O address dword: 6-bit texel offsets at bits 0, 8 and 16 (GCN3 ISA, MIMG address order)
constexpr uint32_t mimg_offsets(const int8_t* o) {
    return (o[0] & 0x3Fu) | (o[1] & 0x3Fu) << 8 | (o[2] & 0x3Fu) << 16;
}
constexpr uint16_t kMimgO = 0x10u; // opcode distance of the _O forms


// Coordinates c (s0 components) for the MIMG address: the layer rounded half to even (GFX6-8 truncate it), cube
// directions as face coordinates in [1, 2] and face + 8 * layer, the layer clamped first as the hardware clamps the
// sum (ac_nir_lower_tex_coords). With d (ddx.xyz, ddy.xyz) cube derivatives become face ones in d[0..1], d[3..4].
void Cg::tex_coords(const TexGeom& g, Opd* c, bool round, Opd* d) {
    if (g.layer != kNoComp && (round || g.cube)) {
        Opd l = c[static_cast<uint8_t>(g.layer)];
        if (g.cube) {
            const Opd t = tv();
            valu(VOp::kMaxF, t, H(kInl0), l);
            l = t;
        }
        if (round) {
            const Opd t = tv();
            valu(VOp::kRndne, t, l);
            l = t;
        }
        c[static_cast<uint8_t>(g.layer)] = l;
    }
    if (!g.cube) return;
    const Opd x = c[0], y = c[1], z = c[2];
    const Opd sc = tv(), tc = tv(), ma = tv(), id = tv(), rma = tv(), fx = tv(), fy = tv();
    Opd fz = tv();
    valu(VOp::kCubesc, sc, x, y, z);
    valu(VOp::kCubetc, tc, x, y, z);
    valu(VOp::kCubema, ma, x, y, z);
    valu(VOp::kCubeid, id, x, y, z);
    Opd am = ma;
    am.mods = kAbs;
    valu(VOp::kRcp, rma, am);
    valu(VOp::kMadak, fx, sc, rma, {}, false, f32_bits(1.5f));
    valu(VOp::kMadak, fy, tc, rma, {}, false, f32_bits(1.5f));
    if (d) cube_derivs(sc, tc, ma, id, rma, d);
    if (g.layer != kNoComp) valu(VOp::kMadmk, fz, vgpr(c[static_cast<uint8_t>(g.layer)]), id, {}, false, f32_bits(8.0f));
    else fz = id;
    c[0] = fx, c[1] = fy, c[2] = fz;
}

// Derivatives of the face coordinates sc / |ma|, tc / |ma| from those of the direction: the major axis and face
// coordinate components of face id with their signs (2 ma from v_cubema), then d(sc / ma) = (dsc - sc dma / ma) / ma
void Cg::cube_derivs(Opd sc, Opd tc, Opd ma, Opd id, Opd rma, Opd* d) {
    auto mask = [&](VOp cmp, Opd a, Opd b) {
        const Opd m = R(vreg(Rc::kS, 2, 2));
        valu(cmp, m, a, b);
        return m;
    };
    const Opd scn = tv(), tcn = tv(), half = tv(), axis = tv(), sgn = tv(), ssc0 = tv(), ssc = tv(), stc = tv();
    const Opd sma0 = tv(), sma = tv();
    valu(VOp::kMulF, scn, sc, rma);
    valu(VOp::kMulF, tcn, tc, rma);
    valu(VOp::kMulF, half, id, H(240u)); // 0.5: axis 0 x, 1 y, 2 z, odd ids the negative faces
    valu(VOp::kTrunc, axis, half);
    const Opd mz = mask(VOp::kCmpGeF, axis, H(244u)), my = mask(VOp::kCmpEqF, axis, H(kInlF1));
    const Opd mnx = mask(VOp::kCmpGeF, axis, H(kInlF1)), mneg = mask(VOp::kCmpNeqF, axis, half);
    const Opd mpos = mask(VOp::kCmpGeF, ma, H(kInl0));
    Opd nsgn = sgn;
    nsgn.mods = kNeg;
    valu(VOp::kCndmask, sgn, H(243u), H(kInlF1), mpos); // sign of ma
    valu(VOp::kCndmask, ssc0, nsgn, sgn, mz);
    valu(VOp::kCndmask, ssc, ssc0, H(kInlF1), my);
    valu(VOp::kCndmask, stc, H(243u), sgn, my);
    valu(VOp::kCndmask, sma0, H(245u), H(244u), mpos); // 2 sgn, -2 on negative faces
    valu(VOp::kCndmask, sma, sma0, H(245u), mneg);
    for (uint8_t i = 0; i < 2; ++i) {
        Opd* v = d + 3 * i;
        const Opd ssel = tv(), tsel = tv(), xy = tv(), msel = tv(), dsc = tv(), dtc = tv(), dma = tv(), dmr = tv();
        Opd ps = tv(), pt = tv();
        valu(VOp::kCndmask, ssel, v[2], v[0], mnx);
        valu(VOp::kCndmask, tsel, v[1], v[2], my);
        valu(VOp::kCndmask, xy, v[0], v[1], my);
        valu(VOp::kCndmask, msel, xy, v[2], mz);
        valu(VOp::kMulF, dsc, ssel, ssc);
        valu(VOp::kMulF, dtc, tsel, stc);
        valu(VOp::kMulF, dma, msel, sma);
        valu(VOp::kMulF, dmr, dma, rma);
        valu(VOp::kMulF, ps, dmr, scn);
        valu(VOp::kMulF, pt, dmr, tcn);
        ps.mods = pt.mods = kNeg;
        const Opd fx = tv(), fy = tv();
        valu(VOp::kMadF, fx, dsc, rma, ps);
        valu(VOp::kMadF, fy, dtc, rma, pt);
        v[0] = fx, v[1] = fy;
    }
}

// Appends the coordinates and the slice of arrays (cubes carry it in the third face coordinate)
uint8_t Cg::tex_addr(const TexGeom& g, const Opd* c, Opd* slot, uint8_t n) {
    for (uint8_t k = 0; k < g.dims; ++k) slot[n++] = c[k];
    if (g.layer != kNoComp && !g.cube) slot[n++] = c[static_cast<uint8_t>(g.layer)];
    return n;
}

// TEX / TXP / TXL / TXB: the MIMG address is (offsets, bias, reference, coordinates, slice, lod) as ACO orders it
bool Cg::emit_sample(const S::Inst& ins) {
    const TexGeom g = tex_geom(ins.target);
    const bool txp = ins.op == S::Op::kTxp, txl = ins.op == S::Op::kTxl, txb = ins.op == S::Op::kTxb;
    if (!g.ok || ins.unit >= kGcnTexUnits || (txp && g.da()) || (g.ref == kRefS1 && !txl && !txb)) return false;
    Opd c[4], s1[2];
    for (uint8_t k = 0; k < 4; ++k) c[k] = fetch(ins.src[0], S::swz_comp(ins.src[0].swizzle, k), false);
    if (txl || txb || g.ref == kRefS1)
        for (uint8_t k = 0; k < 2; ++k) s1[k] = fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, k), false);
    if (!ok || !plan_dst(ins.dst)) return false;
    if (txp) {
        const Opd r = tv();
        valu(VOp::kRcp, r, c[3]);
        for (uint8_t k = 0; k < 3; ++k)
            if (k < g.dims || k == g.ref) {
                const Opd t = tv();
                valu(VOp::kMulF, t, c[k], r);
                c[k] = t;
            }
    }
    tex_coords(g, c, true);
    Opd slot[8];
    uint8_t n = 0;
    const bool offs = S::has_tex_offset(ins);
    if (offs) slot[n++] = vgpr(L(mimg_offsets(ins.offset)));
    if (txb) slot[n++] = s1[0];
    if (g.ref != kNoComp) slot[n++] = g.ref == kRefS1 ? s1[1] : c[static_cast<uint8_t>(g.ref)];
    n = tex_addr(g, c, slot, n);
    if (txl) slot[n++] = s1[0];
    const bool sh = g.ref != kNoComp;
    // IMAGE_SAMPLE{,_C}{,_L,_B,_LZ}: vertex and compute stages have no derivatives and sample level 0
    const uint16_t op = txl ? (sh ? 0x2Cu : 0x24u) : txb ? (sh ? 0x2Du : 0x25u) : !fs ? (sh ? 0x2Fu : 0x27u)
                                                                                    : (sh ? 0x28u : 0x20u);
    const Opd addr = collect(slot, n);
    Opd t, s;
    tex_desc(ins.unit, true, t, s);
    const Opd res = mimg(offs ? op + kMimgO : op, addr, t, s, 0xF, mimg_fl(g));
    for (uint8_t k = 0; k < 4; ++k)
        if ((ins.dst.mask >> k) & 1u) write(k, R(res.v, k), ins.dst.sat);
    commit_dst(ins.dst);
    return ok;
}

// TXF: IMAGE_LOAD_MIP (coordinates, layer, lod) or IMAGE_LOAD without a lod. Multisampled targets: IMAGE_LOAD
// with the sample (fragment) index last, which addresses the samples directly without FMASK
bool Cg::emit_fetch(const S::Inst& ins) {
    const TexGeom g = tex_geom(ins.target, true);
    if (!g.ok || g.cube || g.ref != kNoComp || ins.unit >= kGcnTexUnits) return false;
    const uint8_t nc = static_cast<uint8_t>(g.dims + (g.layer != kNoComp ? 1u : 0u));
    Opd slot[5];
    for (uint8_t k = 0; k < nc; ++k) slot[k] = fetch(ins.src[0], S::swz_comp(ins.src[0].swizzle, k), false);
    for (uint8_t k = 0; k < g.dims; ++k) // IMAGE_LOAD has no offset form
        if (ins.offset[k]) {
            const Opd t = tv();
            valu(VOp::kAddI, t, H(inline_int(ins.offset[k])), vgpr(slot[k]));
            slot[k] = t;
        }
    const bool ms = S::is_ms(ins.target);
    const bool lod = !ms && ins.src[1].file != S::File::kNone;
    if (ms && ins.src[1].file == S::File::kNone) return false;
    uint8_t n = nc;
    if (lod || ms) slot[n++] = fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, 0), false);
    if (!ok || !plan_dst(ins.dst, Haz::kNone)) return false;
    if (ins.target == S::TexTarget::kBuffer) { // typed load by index: 0 past NUM_RECORDS
        const Opd res = R(vreg(Rc::kV, 4, 1));
        mubuf(kBufLoadFmt4, res, vgpr(slot[0]), texbuf_desc(ins.unit), H(kInl0), 0, kFIdxen);
        wait_vm();
        for (uint8_t k = 0; k < 4; ++k)
            if ((ins.dst.mask >> k) & 1u) write(k, R(res.v, k), false);
        commit_dst(ins.dst);
        return ok;
    }
    const Opd addr = collect(slot, n);
    Opd t, s;
    tex_desc(ins.unit, false, t, s);
    const Opd res = mimg(lod ? 1u : 0u, addr, t, {}, 0xF, static_cast<uint16_t>(kFUnorm | (g.da() ? kFDa : 0)));
    for (uint8_t k = 0; k < 4; ++k)
        if ((ins.dst.mask >> k) & 1u) write(k, R(res.v, k), false);
    commit_dst(ins.dst);
    return ok;
}

// TXS from the T# fields as Mesa ac_nir_lower_resinfo computes it on GFX6-8: sizes of BASE_LEVEL + lod, layers
// LAST_ARRAY - BASE_ARRAY + 1 (cube arrays in cubes), levels LAST_LEVEL - BASE_LEVEL + 1
bool Cg::emit_size(const S::Inst& ins) {
    const TexGeom g = tex_geom(ins.target, true);
    if (!g.ok || ins.unit >= kGcnTexUnits) return false;
    const Opd lod = fetch(ins.src[0], S::swz_comp(ins.src[0].swizzle, 0), false);
    if (!ok || !plan_dst(ins.dst)) return false;
    if (ins.target == S::TexTarget::kBuffer) { // elements: V# NUM_RECORDS
        const Opd v = texbuf_desc(ins.unit);
        const Opd res[4] = {R(v.v, 2), H(kInl0), H(kInl0), H(kInl0)};
        for (uint8_t k = 0; k < 4; ++k)
            if ((ins.dst.mask >> k) & 1u) write(k, res[k], false);
        commit_dst(ins.dst);
        return ok;
    }
    Opd t, s;
    tex_desc(ins.unit, false, t, s);
    auto w = [&](uint8_t k) { return R(t.v, k); };
    auto ic = [](uint32_t v) { return H(128u + v); };
    const Opd base = tv(), lvl = tv();
    valu(VOp::kBfeU, base, w(3), ic(12), ic(4)); // BASE_LEVEL
    valu(VOp::kAddI, lvl, lod, base);
    auto minified = [&](Opd word, uint32_t off, uint32_t bits) {
        const Opd a = tv(), b = tv(), c = tv(), r = tv();
        valu(VOp::kBfeU, a, word, ic(off), ic(bits));
        valu(VOp::kAddI, b, ic(1), a);
        valu(VOp::kLshrrev, c, lvl, b);
        valu(VOp::kMaxU, r, ic(1), c);
        return r;
    };
    Opd res[4] = {minified(w(2), 0, 14), ic(0), ic(0), {}};
    if (g.dims >= 2u) res[1] = minified(w(2), 14, 14);
    if (ins.target == S::TexTarget::k3D) res[2] = minified(w(4), 0, 13);
    if (g.layer != kNoComp) {
        const Opd la = tv(), fa = tv(), df = tv(), l = tv();
        valu(VOp::kBfeU, la, w(5), ic(13), ic(13));
        valu(VOp::kBfeU, fa, w(5), ic(0), ic(13));
        valu(VOp::kSubI, df, la, fa);
        valu(VOp::kAddI, l, ic(1), df);
        Opd layers = l;
        if (g.cube) { // faces / 6 = mulhi(faces, 0xAAAAAAAB) >> 2
            const Opd hi = tv(), q = tv();
            valu(VOp::kMulHiU, hi, l, vgpr(L(0xAAAAAAABu)));
            valu(VOp::kLshrrev, q, ic(2), hi);
            layers = q;
        }
        res[g.dims == 1u ? 1 : 2] = layers; // 1D arrays report layers in y
    }
    const Opd ll = tv(), bl = tv(), df = tv(), n = tv();
    valu(VOp::kBfeU, ll, w(3), ic(16), ic(4)); // LAST_LEVEL
    valu(VOp::kBfeU, bl, w(3), ic(12), ic(4));
    valu(VOp::kSubI, df, ll, bl);
    valu(VOp::kAddI, n, ic(1), df);
    res[3] = n;
    for (uint8_t k = 0; k < 4; ++k)
        if ((ins.dst.mask >> k) & 1u) write(k, res[k], false);
    commit_dst(ins.dst);
    return ok;
}

// IMAGE_GATHER4_LZ / _C_LZ{,_O} (base level, dmask selects the component) and IMAGE_GET_LOD (aco_opcodes.py) with
// the coordinates of emit_sample; gathers take 2D and cube targets, LOD queries ignore the layer and the reference.
// GFX6-8 gather integer texels from the footprint half a texel up and right: the coordinates move back; cube
// maps of 8_8_8_8 texels gather them as USCALED / SSCALED, converted back (ACO tg4_integer_workarounds)
bool Cg::emit_gather_lod(const S::Inst& ins) {
    const bool gather = ins.op == S::Op::kTg4;
    const TexGeom g = tex_geom(ins.target);
    if (!g.ok || ins.target == S::TexTarget::kBuffer || ins.unit >= kGcnTexUnits) return false;
    bool integer = false, sint = false;
    if (gather) {
        if (g.dims != 2u && !g.cube) return false;
        for (const S::Sampler& sp : ir.samplers)
            if (sp.unit == ins.unit) integer = sp.ret != S::TexRet::kFloat, sint = sp.ret == S::TexRet::kInt;
    } else if (!fs) {
        return false;
    }
    const bool sh = gather && g.ref != kNoComp;
    Opd c[4], ref;
    for (uint8_t k = 0; k < 4; ++k) c[k] = fetch(ins.src[0], S::swz_comp(ins.src[0].swizzle, k), false);
    if (sh) ref = g.ref == kRefS1 ? fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, 1), false) : c[static_cast<uint8_t>(g.ref)];
    uint8_t dmask = 0x1;
    if (gather && !sh) {
        if (ins.src[1].file != S::File::kImm) return false;
        dmask = static_cast<uint8_t>(1u << (ir.imm[ins.src[1].index * 4u + S::swz_comp(ins.src[1].swizzle, 0)] & 3u));
    }
    if (!ok || !plan_dst(ins.dst, Haz::kNone)) return false;
    tex_coords(g, c, gather);
    Opd t, s;
    tex_desc(ins.unit, true, t, s);
    auto ic = [](uint32_t v) { return H(128u + v); };
    Opd scaled; // integer cube gather of 8_8_8_8 texels
    if (integer && g.cube) {
        const Opd df = tv(), a = tv(), o = tv(), w1 = tv();
        scaled = R(vreg(Rc::kS, 2, 2));
        valu(VOp::kBfeU, df, R(t.v, 1), ic(20), ic(6)); // DATA_FORMAT
        valu(VOp::kCmpEqU, scaled, ic(kGcnImgFmt8_8_8_8), df);
        valu(VOp::kAnd, a, L(~(0xFu << 26)), R(t.v, 1));
        valu(VOp::kOr, o, L((sint ? 3u : 2u) << 26), a); // NUM_FORMAT SSCALED / USCALED
        valu(VOp::kCndmask, w1, R(t.v, 1), o, scaled);
        const Opd t2 = R(vreg(Rc::kS, 8, 4));
        for (uint8_t k = 0; k < 8; ++k) copy(R(t2.v, k), k == 1 ? w1 : R(t.v, k));
        t = t2;
    }
    if (integer) {
        Opd half[2] = {H(241u), H(241u)}; // -0.5 texels of rectangles and unnormalized samplers
        if (!g.rect) {
            // -0.5 / size of the base level (T# WIDTH, HEIGHT minified by BASE_LEVEL)
            const Opd base = tv(), unrm = tv(), un = R(vreg(Rc::kS, 2, 2));
            valu(VOp::kBfeU, base, R(t.v, 3), ic(12), ic(4));
            valu(VOp::kBfeU, unrm, R(s.v, 0), ic(15), ic(1)); // FORCE_UNNORMALIZED
            valu(VOp::kCmpNeU, un, H(kInl0), unrm);
            for (uint8_t k = 0; k < 2; ++k) {
                const Opd a = tv(), b = tv(), sh = tv(), sz = tv(), f = tv(), r = tv(), h = tv(), sel = tv();
                valu(VOp::kBfeU, a, R(t.v, 2), ic(14u * k), ic(14));
                valu(VOp::kAddI, b, ic(1), a);
                valu(VOp::kLshrrev, sh, base, b);
                valu(VOp::kMaxU, sz, ic(1), sh);
                valu(VOp::kCvtF32U32, f, sz);
                valu(VOp::kRcp, r, f);
                valu(VOp::kMulF, h, H(241u), r);
                valu(VOp::kCndmask, sel, h, H(241u), un);
                half[k] = sel;
            }
        }
        for (uint8_t k = 0; k < 2; ++k) {
            const Opd m = tv();
            valu(VOp::kAddF, m, c[k], half[k]);
            c[k] = m;
        }
    }
    Opd slot[6];
    uint8_t n = 0;
    const bool offs = S::has_tex_offset(ins);
    if (offs) slot[n++] = vgpr(L(mimg_offsets(ins.offset)));
    if (sh) slot[n++] = ref;
    n = tex_addr(g, c, slot, n);
    const Opd addr = collect(slot, n);
    const uint16_t op = static_cast<uint16_t>((!gather ? 0x60u : sh ? 0x4Fu : 0x47u) + (offs ? kMimgO : 0u));
    const Opd res = mimg(op, addr, t, s, gather ? dmask : 0x3, mimg_fl(g), gather);
    for (uint8_t k = 0; k < 4; ++k) {
        if (!((ins.dst.mask >> k) & 1u)) continue;
        Opd r = (!gather && k >= 2) ? H(kInl0) : R(res.v, k);
        if (scaled.k != Opd::kNo) {
            const Opd cv = tv(), sel = tv();
            valu(sint ? VOp::kCvtI32F32 : VOp::kCvtU32F32, cv, r);
            valu(VOp::kCndmask, sel, r, cv, scaled);
            r = sel;
        }
        write(k, r, ins.dst.sat);
    }
    commit_dst(ins.dst);
    return ok;
}

// TXD: IMAGE_SAMPLE_D / _C_D{,_O} (offsets, reference, ddx, ddy, coordinates, slice); cube derivatives projected
// onto the face. The shadow cube array keeps its reference in s1.y, where TXD has ddx: GLSL has no such textureGrad.
bool Cg::emit_txd(const S::Inst& ins) {
    const TexGeom g = tex_geom(ins.target);
    if (!g.ok || ins.target == S::TexTarget::kBuffer || g.ref == kRefS1 || ins.unit >= kGcnTexUnits) return false;
    const uint8_t nd = g.cube ? 3u : g.dims;
    Opd c[4], d[6];
    for (uint8_t k = 0; k < 4; ++k) c[k] = fetch(ins.src[0], S::swz_comp(ins.src[0].swizzle, k), false);
    for (uint8_t k = 0; k < nd; ++k) {
        d[k] = fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, k), false);
        d[3 + k] = fetch(ins.src[2], S::swz_comp(ins.src[2].swizzle, k), false);
    }
    if (!ok || !plan_dst(ins.dst, Haz::kNone)) return false;
    tex_coords(g, c, true, g.cube ? d : nullptr);
    const uint8_t na = g.cube ? 2u : g.dims;
    Opd slot[12];
    uint8_t n = 0;
    const bool offs = S::has_tex_offset(ins);
    if (offs) slot[n++] = vgpr(L(mimg_offsets(ins.offset)));
    if (g.ref != kNoComp) slot[n++] = c[static_cast<uint8_t>(g.ref)];
    for (uint8_t k = 0; k < na; ++k) slot[n++] = d[k];
    for (uint8_t k = 0; k < na; ++k) slot[n++] = d[3 + k];
    n = tex_addr(g, c, slot, n);
    const Opd addr = collect(slot, n);
    Opd t, s;
    tex_desc(ins.unit, true, t, s);
    const uint16_t op = g.ref != kNoComp ? 0x2Au : 0x22u;
    const Opd res = mimg(offs ? op + kMimgO : op, addr, t, s, 0xF, mimg_fl(g));
    for (uint8_t k = 0; k < 4; ++k)
        if ((ins.dst.mask >> k) & 1u) write(k, R(res.v, k), ins.dst.sat);
    commit_dst(ins.dst);
    return ok;
}

// InterpC / InterpS / InterpO: the input's parameter at the centroid barycentrics, or at the center ones moved by
// their quad differences times the offset (Mesa's interp_at_offset); sample positions from opts.samples
bool Cg::emit_interp(const S::Inst& ins) {
    const S::Dst& d = ins.dst;
    const S::Src& s = ins.src[0];
    if (!fs || s.file != S::File::kInput || s.index >= in_param.size()) return false;
    const S::Io& io = ir.inputs[s.index];
    const int32_t p = in_param[s.index];
    const bool own = p < 0 || io.interp == S::Interp::kFlat || (ins.op == S::Op::kInterpS && opts.samples <= 1u);
    const uint8_t lin = io.interp == S::Interp::kNoPerspective ? 1u : 0u;
    Opd bi, bj;
    if (!own && ins.op == S::Op::kInterpC) {
        bi = R(ij[lin][2][0]), bj = R(ij[lin][2][1]);
    } else if (!own) {
        Opd ox = tv(), oy = tv();
        if (ins.op == S::Op::kInterpO) { // FragCoord axes to the raster's: y scales with pipe::coord_rows
            copy(ox, plain(fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, 0), true)));
            valu(VOp::kMulF, oy, R(r_yscale), plain(fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, 1), true)));
        } else { // standard locations in 4-bit sixteenths, sample k in bits 4k..4k+3
            if (opts.samples > 8u) return false;
            const float (*pos)[2] = gpu::pipe::sample_positions(opts.samples);
            uint32_t nib[2] = {};
            for (uint32_t k = 0; k < opts.samples; ++k)
                for (uint32_t a = 0; a < 2; ++a) nib[a] |= (static_cast<uint32_t>(pos[k][a] * 16.0f) & 15u) << (k * 4u);
            const Opd sid = tv(), sh = tv();
            valu(VOp::kAnd, sid, L(opts.samples - 1u), plain(fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, 0), false)));
            valu(VOp::kLshlrev, sh, H(128u + 2u), sid);
            for (uint32_t a = 0; a < 2; ++a) {
                const Opd n = tv(), f = tv(), sx = tv();
                valu(VOp::kBfeU, n, L(nib[a]), sh, H(128u + 4u));
                valu(VOp::kCvtF32U32, f, n);
                valu(VOp::kMulF, sx, L(0x3D800000u), f); // / 16
                valu(VOp::kAddF, a ? oy : ox, L(0xBF000000u), sx); // - 0.5
            }
        }
        bi = tv(), bj = tv();
        for (uint32_t k = 0; k < 2; ++k) {
            const Opd c = R(ij[lin][1][k]), gx = tv(), gy = tv(), t = tv();
            quad_diff(gx, c, true, false);
            quad_diff(gy, c, false, false);
            valu(VOp::kMadF, t, gx, ox, c);
            valu(VOp::kMadF, k ? bj : bi, gy, oy, t);
        }
    }
    for (uint8_t c = 0; c < 5; ++c) comp_first[c] = static_cast<uint32_t>(src_regs.size());
    if (!ok || !plan_dst(d, Haz::kNone)) return false;
    for (uint8_t c = 0; c < 4; ++c) {
        if (!((d.mask >> c) & 1u)) continue;
        const uint8_t ch = S::swz_comp(s.swizzle, c);
        if (own) {
            write(c, R(io_reg(in_vr, s.index, ch)), d.sat);
            continue;
        }
        const Opd v = tv();
        intrp(v, static_cast<uint32_t>(p), ch, bi, bj);
        if (r_face != kNone && io.sem == S::Sem::kColor) { // two-sided: the back colour in the next parameter
            const Opd b = tv(), f = tv(), front = R(vreg(Rc::kS, 2, 2));
            intrp(b, static_cast<uint32_t>(p) + 1u, ch, bi, bj);
            valu(VOp::kCmpLtF, front, H(kInl0), R(r_face));
            valu(VOp::kCndmask, f, b, v, front);
            write(c, f, d.sat);
            continue;
        }
        write(c, v, d.sat);
    }
    commit_dst(d);
    return ok;
}

bool Cg::emit_inst(const S::Inst& ins) {
    if (!emit_inst1(ins)) return false;
    if (tcs) tcs_mirror(ins.dst);
    return ok;
}
bool Cg::emit_inst1(const S::Inst& ins) {
    begin_inst();
    if (S::is_interp(ins.op)) return emit_interp(ins);
    // texel offsets only on the ops and axes taking them: none for cubes, TXP and LOD queries
    if (S::has_tex_offset(ins)) {
        const S::Op o = ins.op;
        const bool op_ok =
            o == S::Op::kTex || o == S::Op::kTxb || o == S::Op::kTxl || o == S::Op::kTxd || o == S::Op::kTxf || o == S::Op::kTg4;
        for (uint8_t k = 0; k < 3; ++k)
            if (ins.offset[k] && (!op_ok || k >= S::offset_axes(ins.target) || ins.offset[k] < S::kMinTexelOffset ||
                                  ins.offset[k] > S::kMaxTexelOffset))
                return false;
    }
    switch (ins.op) {
        case S::Op::kNop:
            return true;
        case S::Op::kTex:
        case S::Op::kTxp:
        case S::Op::kTxl:
        case S::Op::kTxb:
            return emit_sample(ins);
        case S::Op::kTxf:
            return emit_fetch(ins);
        case S::Op::kTxs:
            return emit_size(ins);
        case S::Op::kTg4:
        case S::Op::kLodq:
            return emit_gather_lod(ins);
        case S::Op::kTxd:
            return emit_txd(ins);
        case S::Op::kIf: case S::Op::kElse: case S::Op::kEndIf: case S::Op::kLoop: case S::Op::kEndLoop:
        case S::Op::kBreak: case S::Op::kCont: case S::Op::kRet: case S::Op::kKill:
            return emit_cf(ins);
        case S::Op::kLdG: case S::Op::kStG: case S::Op::kAtomG: case S::Op::kLdS: case S::Op::kStS:
        case S::Op::kAtomS: case S::Op::kBarrier: case S::Op::kMemBar: case S::Op::kLdImg: case S::Op::kStImg:
        case S::Op::kAtomImg:
            return emit_mem(ins);
        case S::Op::kEmit: case S::Op::kEndPrim:
            return gs && gs_emit(ins.op == S::Op::kEmit, ins.unit);
        default:
            return emit_alu(ins);
    }
}


// --- analysis before selection ---

// Temp components written only at the top level by moves of uniform values (immediates, constants, uniform temps)
void find_uniform(Cg& g) {
    const uint32_t n = g.ir.temps * 4u;
    for (uint32_t i = 0; i < n; ++i) g.uniform[i] = g.temp_arr[i / 4u] < 0 ? 1 : 0;
    for (bool changed = true; changed;) {
        changed = false;
        int32_t depth = 0;
        for (const S::Inst& ins : g.ir.code) {
            if (ins.op == S::Op::kIf || ins.op == S::Op::kLoop) ++depth;
            if (ins.op == S::Op::kEndIf || ins.op == S::Op::kEndLoop) --depth;
            const S::Dst& d = ins.dst;
            if (d.file != S::File::kTemp || d.index >= g.ir.temps) continue;
            for (uint8_t c = 0; c < 4; ++c) {
                if (!((d.mask >> c) & 1u) || !g.uniform[d.index * 4u + c]) continue;
                bool u = ins.op == S::Op::kMov && depth == 0 && !d.sat && d.rel == S::kNoRel;
                const S::Src& s = ins.src[0];
                if (u) {
                    const uint8_t sc = S::swz_comp(s.swizzle, c);
                    u = !s.neg && !s.abs && s.rel == S::kNoRel &&
                        (s.file == S::File::kImm || s.file == S::File::kConst ||
                         (s.file == S::File::kTemp && g.uniform[s.index * 4u + sc]));
                }
                if (!u) g.uniform[d.index * 4u + c] = 0, changed = true;
            }
        }
    }
}

// Temp arrays with relative accesses live in scratch: per lane, 16 bytes per temp, then a dummy vec4
bool find_arrays(Cg& g) {
    for (uint32_t t = 0; t < g.ir.temps; ++t) g.temp_arr[t] = -1;
    auto mark = [&](uint32_t index, uint32_t rel) {
        if (rel == S::kNoRel) return true;
        for (const S::TempArray& a : g.ir.arrays) {
            if (index < a.first || index >= a.first + a.len) continue;
            if (g.temp_arr[a.first] >= 0) return true;
            const ScrArray sa{a.first, a.len, g.scratch_lane};
            if (!g.arrays.push(sa)) return false;
            for (uint32_t t = a.first; t < a.first + a.len; ++t) g.temp_arr[t] = static_cast<int32_t>(g.arrays.size() - 1);
            g.scratch_lane += a.len * 16u;
            return true;
        }
        return false;
    };
    for (const S::Inst& ins : g.ir.code) {
        if (ins.dst.file == S::File::kTemp && !mark(ins.dst.index, ins.dst.rel)) return false;
        for (const S::Src& s : ins.src)
            if (s.file == S::File::kTemp && !mark(s.index, s.rel)) return false;
    }
    if (!g.arrays.empty()) g.dummy_off = g.scratch_lane, g.scratch_lane += 16u;
    return true;
}

// --- liveness and register allocation ---

uint32_t def_of(const MInst& m) { return m.d.k == Opd::kReg ? m.d.v : kNone; }
template <class F> void for_uses(const MInst& m, F f) {
    for (const Opd& o : m.s)
        if (o.k == Opd::kReg) f(o.v);
    if ((m.fl & kFDefReads) && m.d.k == Opd::kReg) f(m.d.v);
}

struct Bits {
    Vec<uint32_t> w;
    size_t words = 0;
    bool init(size_t rows, size_t n) {
        words = (n + 31) / 32;
        if (!w.resize(rows * words)) return false;
        for (uint32_t& x : w) x = 0;
        return true;
    }
    uint32_t* row(size_t r) { return w.data() + r * words; }
};
inline void bset(uint32_t* b, uint32_t i) { b[i / 32] |= 1u << (i % 32); }
inline void bclr(uint32_t* b, uint32_t i) { b[i / 32] &= ~(1u << (i % 32)); }

struct Alloc {
    Cg& g;
    uint32_t s_limit = 0, v_limit = 256;
    Vec<uint32_t> start, end;
    Vec<uint32_t> entry; // live-in bits of the entry block
    Bits lin, lout;      // live-in and live-out bits per block
    // VGPR groups hold each register from its first def to its last read: [cstart, cend] at cbase[v] + k
    Vec<uint32_t> cbase, cstart, cend;
    bool split(uint32_t v) const {
        const VReg& r = g.regs[v];
        return r.rc == Rc::kV && r.size > 1 && r.size <= 32 && r.fixed < 0 && !(r.flags & kRegWhole);
    }
    // memory instructions read and write groups whole from their first register, the others one register
    static bool whole_op(const MInst& m, const Opd& o) {
        return !o.off && (m.k == Mk::kMimg || m.k == Mk::kMubuf || m.k == Mk::kSmrd);
    }
    Vec<int32_t> phys;
    Vec<uint8_t> spilled;
    Vec<uint32_t> hint;
    uint32_t v_used = 0, s_used = 0;
    // spill state across rounds
    Vec<int32_t> slot;   // V spill slot per vreg
    Vec<int32_t> lane;   // S spill lane per vreg
    uint32_t nslots = 0, nlanes = 0;
    Vec<uint32_t> lane_regs;

    explicit Alloc(Cg& c) : g(c) {}

    uint32_t blk_end(uint32_t b) const {
        return b + 1 < g.blk_start.size() ? g.blk_start[b + 1] : static_cast<uint32_t>(g.code.size());
    }

    bool liveness() {
        const uint32_t nv = static_cast<uint32_t>(g.regs.size()), nb = static_cast<uint32_t>(g.blk_start.size());
        const uint32_t npos = static_cast<uint32_t>(g.code.size()) * 2u + 2u;
        if (!start.resize(nv) || !end.resize(nv)) return false;
        for (uint32_t v = 0; v < nv; ++v) start[v] = kNone, end[v] = 0;
        // successor lists
        Vec<uint32_t> sfirst, slist;
        if (!sfirst.resize(nb + 1) || !slist.resize(g.edges.size())) return false;
        for (uint32_t& x : sfirst) x = 0;
        for (const Edge& e : g.edges) ++sfirst[e.from + 1];
        for (uint32_t b = 0; b < nb; ++b) sfirst[b + 1] += sfirst[b];
        {
            Vec<uint32_t> fill;
            if (!fill.copy_from(sfirst)) return false;
            for (const Edge& e : g.edges) slist[fill[e.from]++] = e.to;
        }
        Bits& in = lin;
        Bits& out = lout;
        if (!in.init(nb, nv) || !out.init(nb, nv)) return false;
        Vec<uint32_t> live;
        if (!live.resize(in.words)) return false;
        auto whole = [&](uint32_t v) { return (g.regs[v].flags & kRegWhole) != 0; };
        auto transfer = [&](uint32_t b) {
            for (size_t i = 0; i < in.words; ++i) live[i] = out.row(b)[i];
            for (uint32_t i = blk_end(b); i-- > g.blk_start[b];) {
                const MInst& m = g.code[i];
                const uint32_t d = def_of(m);
                if (d != kNone && !(m.fl & kFDefReads)) bclr(live.data(), d);
                for_uses(m, [&](uint32_t u) { bset(live.data(), u); });
            }
        };
        for (bool changed = true; changed;) {
            changed = false;
            for (uint32_t b = nb; b-- > 0;) {
                uint32_t* o = out.row(b);
                for (uint32_t k = sfirst[b]; k < sfirst[b + 1]; ++k) {
                    const uint32_t* si = in.row(slist[k]);
                    for (size_t i = 0; i < in.words; ++i) o[i] |= si[i];
                }
                transfer(b);
                uint32_t* ib = in.row(b);
                for (size_t i = 0; i < in.words; ++i)
                    if (ib[i] != live[i]) ib[i] = live[i], changed = true;
            }
        }
        if (!entry.resize(in.words)) return false;
        for (size_t i = 0; nb && i < in.words; ++i) entry[i] = in.row(0)[i];
        // intervals: use at i ends at 2i, def at i starts at 2i + 1 (2i when it must not overlap its sources)
        auto widen = [&](uint32_t v, uint32_t s, uint32_t e) {
            if (start[v] == kNone || s < start[v]) start[v] = s;
            if (e > end[v]) end[v] = e;
        };
        for (uint32_t b = 0; b < nb; ++b) {
            const uint32_t f = g.blk_start[b], e = blk_end(b);
            if (f == e) continue;
            for (size_t w = 0; w < in.words; ++w) {
                for (uint32_t x = out.row(b)[w]; x; x &= x - 1) {
                    const uint32_t v = static_cast<uint32_t>(w * 32 + __builtin_ctz(x));
                    widen(v, 2u * (e - 1u) + 1u, 2u * (e - 1u) + 1u);
                }
                for (uint32_t x = in.row(b)[w]; x; x &= x - 1) {
                    const uint32_t v = static_cast<uint32_t>(w * 32 + __builtin_ctz(x));
                    widen(v, 2u * f, 2u * f);
                }
            }
            for (uint32_t i = f; i < e; ++i) {
                const MInst& m = g.code[i];
                for_uses(m, [&](uint32_t u) { widen(u, 2u * i, 2u * i); });
                const uint32_t d = def_of(m);
                if (d != kNone) {
                    const uint32_t p = (m.fl & kFEarly) ? 2u * i : 2u * i + 1u;
                    widen(d, p, p);
                }
            }
        }
        for (uint32_t v = 0; v < nv; ++v)
            if (whole(v) || g.regs[v].fixed >= 0) {
                if (start[v] == kNone && !whole(v)) continue;
                if (whole(v)) start[v] = 0, end[v] = npos;
                else start[v] = 0; // hardware inputs are defined at entry
            }
        return group_liveness();
    }

    bool group_liveness() {
        const uint32_t nv = static_cast<uint32_t>(g.regs.size()), nb = static_cast<uint32_t>(g.blk_start.size());
        if (!cbase.resize(nv + 1)) return false;
        cbase[0] = 0;
        for (uint32_t v = 0; v < nv; ++v) cbase[v + 1] = cbase[v] + (split(v) ? g.regs[v].size : 0u);
        if (!cstart.resize(cbase[nv]) || !cend.resize(cbase[nv])) return false;
        for (uint32_t k = 0; k < cbase[nv]; ++k) cstart[k] = kNone, cend[k] = 0;
        auto widen = [&](uint32_t v, const MInst* m, const Opd* o, uint32_t p) {
            if (!split(v)) return;
            const bool all = !m || whole_op(*m, *o);
            for (uint32_t k = all ? 0u : o->off; k < (all ? g.regs[v].size : o->off + 1u); ++k) {
                uint32_t& a = cstart[cbase[v] + k];
                uint32_t& e = cend[cbase[v] + k];
                if (a == kNone || p < a) a = p;
                if (p > e) e = p;
            }
        };
        for (uint32_t b = 0; b < nb; ++b) {
            const uint32_t f = g.blk_start[b], e = blk_end(b);
            if (f == e) continue;
            for (size_t w = 0; w < lout.words; ++w) {
                for (uint32_t x = lout.row(b)[w]; x; x &= x - 1)
                    widen(static_cast<uint32_t>(w * 32 + __builtin_ctz(x)), nullptr, nullptr, 2u * (e - 1u) + 1u);
                for (uint32_t x = lin.row(b)[w]; x; x &= x - 1)
                    widen(static_cast<uint32_t>(w * 32 + __builtin_ctz(x)), nullptr, nullptr, 2u * f);
            }
            for (uint32_t i = f; i < e; ++i) {
                const MInst& m = g.code[i];
                for (const Opd& o : m.s)
                    if (o.k == Opd::kReg) widen(o.v, &m, &o, 2u * i);
                if (m.d.k != Opd::kReg) continue;
                if (m.fl & kFDefReads) widen(m.d.v, &m, &m.d, 2u * i);
                widen(m.d.v, &m, &m.d, (m.fl & kFEarly) ? 2u * i : 2u * i + 1u);
            }
        }
        for (uint32_t v = 0; v < nv; ++v)
            for (uint32_t k = cbase[v]; k < cbase[v + 1] && start[v] != kNone; ++k)
                if (cstart[k] == kNone) cstart[k] = start[v], cend[k] = end[v];
        return true;
    }

    // Copy coalescing: the ends of VGPR copies become one vreg when they do not interfere (Chaitin: neither is live
    // at a def of the other, copies between them aside), on the logical CFG as VGPR writes follow exec
    static constexpr uint32_t kCoalesceWork = 4096; // liveness queries per attempted merge
    bool coalesce() {
        const uint32_t nv = static_cast<uint32_t>(g.regs.size()), nc = static_cast<uint32_t>(g.code.size());
        auto ok_reg = [&](uint32_t v) {
            const VReg& r = g.regs[v];
            return r.rc == Rc::kV && r.size == 1 && r.fixed < 0 && start[v] != kNone &&
                   !(r.flags & (kRegWhole | kRegRemat | kRegDemote));
        };
        auto cand = [&](const MInst& m) {
            return m.k == Mk::kCopy && m.d.k == Opd::kReg && m.s[0].k == Opd::kReg && !m.d.off && !m.s[0].off &&
                   !m.s[0].mods && m.d.v != m.s[0].v && ok_reg(m.d.v) && ok_reg(m.s[0].v);
        };
        uint32_t ncand = 0;
        for (const MInst& m : g.code) ncand += cand(m);
        if (!ncand) return true;
        // occurrences per vreg in code order, one per instruction: position, use and def bits
        struct Occ {
            uint32_t pos;
            uint8_t fl;
        };
        constexpr uint8_t kUse = 1, kDef = 2;
        Vec<uint32_t> first, cnt, blk_of, parent, next, tail, ndef, nmem;
        Vec<Occ> occ;
        if (!first.resize(nv + 1) || !cnt.resize(nv) || !blk_of.resize(nc) || !parent.resize(nv) || !next.resize(nv) ||
            !tail.resize(nv) || !ndef.resize(nv) || !nmem.resize(nv))
            return false;
        for (uint32_t b = 0; b < g.blk_start.size(); ++b)
            for (uint32_t i = g.blk_start[b]; i < blk_end(b); ++i) blk_of[i] = b;
        auto each = [](const MInst& m, auto f) {
            for (const Opd& o : m.s)
                if (o.k == Opd::kReg) f(o.v, kUse);
            if (m.d.k == Opd::kReg) f(m.d.v, static_cast<uint8_t>(kDef | ((m.fl & kFDefReads) ? kUse : 0)));
        };
        for (const MInst& m : g.code) each(m, [&](uint32_t v, uint8_t) { ++first[v + 1]; });
        for (uint32_t v = 0; v < nv; ++v) first[v + 1] += first[v];
        if (!occ.resize(first[nv])) return false;
        for (uint32_t i = 0; i < nc; ++i)
            each(g.code[i], [&](uint32_t v, uint8_t fl) {
                Occ* l = &occ[first[v]];
                if (cnt[v] && l[cnt[v] - 1].pos == i) l[cnt[v] - 1].fl |= fl;
                else l[cnt[v]++] = {i, fl};
            });
        for (uint32_t v = 0; v < nv; ++v) {
            parent[v] = tail[v] = v, next[v] = kNone, nmem[v] = 1, ndef[v] = 0;
            for (uint32_t k = 0; k < cnt[v]; ++k) ndef[v] += (occ[first[v] + k].fl & kDef) != 0;
        }
        auto find = [&](uint32_t v) {
            while (parent[v] != v) v = parent[v] = parent[parent[v]];
            return v;
        };
        // first occurrence of v after position j (nullptr: none)
        auto after = [&](uint32_t v, uint32_t j) -> const Occ* {
            const Occ *lo = &occ[first[v]], *hi = lo + cnt[v];
            while (lo < hi) {
                const Occ* m = lo + (hi - lo) / 2;
                if (m->pos <= j) lo = m + 1;
                else hi = m;
            }
            return lo < &occ[first[v]] + cnt[v] ? lo : nullptr;
        };
        auto live_after = [&](uint32_t v, uint32_t j) {
            const uint32_t b = blk_of[j];
            const Occ* o = after(v, j);
            if (o && o->pos < blk_end(b)) return (o->fl & kUse) != 0;
            return (lout.row(b)[v / 32u] >> (v % 32u) & 1u) != 0;
        };
        auto reads = [&](uint32_t v, uint32_t j) {
            const Occ* o = j ? after(v, j - 1) : (cnt[v] ? &occ[first[v]] : nullptr);
            return o && o->pos == j && (o->fl & kUse);
        };
        // some member of class x live at a def of a member of class y, copies from x aside
        auto hits = [&](uint32_t x, uint32_t y) {
            for (uint32_t c = y; c != kNone; c = next[c])
                for (uint32_t k = 0; k < cnt[c]; ++k) {
                    const Occ& o = occ[first[c] + k];
                    if (!(o.fl & kDef)) continue;
                    const MInst& m = g.code[o.pos];
                    if (m.k == Mk::kCopy && m.s[0].k == Opd::kReg && find(m.s[0].v) == x) continue;
                    for (uint32_t d = x; d != kNone; d = next[d])
                        if (live_after(d, o.pos) || ((m.fl & kFEarly) && reads(d, o.pos))) return true;
                }
            return false;
        };
        for (const MInst& m : g.code) {
            if (!cand(m)) continue;
            uint32_t a = find(m.d.v), b = find(m.s[0].v);
            if (a == b) continue;
            const uint64_t work = static_cast<uint64_t>(ndef[a]) * nmem[b] + static_cast<uint64_t>(ndef[b]) * nmem[a];
            if (work > kCoalesceWork || hits(a, b) || hits(b, a)) continue;
            if (nmem[a] < nmem[b]) {
                const uint32_t t = a;
                a = b, b = t;
            }
            parent[b] = a, next[tail[a]] = b, tail[a] = tail[b];
            nmem[a] += nmem[b], ndef[a] += ndef[b];
            g.regs[a].flags |= g.regs[b].flags & kRegSpill;
        }
        // rename to the class vregs and drop the copies that became identities
        Vec<MInst> out;
        Vec<uint32_t> nstart;
        if (!out.reserve(nc) || !nstart.resize(g.blk_start.size())) return false;
        uint32_t b = 0;
        for (uint32_t i = 0; i <= nc; ++i) {
            while (b < g.blk_start.size() && g.blk_start[b] == i) nstart[b++] = static_cast<uint32_t>(out.size());
            if (i == nc) break;
            MInst m = g.code[i];
            if (m.d.k == Opd::kReg) m.d.v = find(m.d.v);
            for (Opd& o : m.s)
                if (o.k == Opd::kReg) o.v = find(o.v);
            if (m.k == Mk::kCopy && same(m.d, m.s[0]) && !m.s[0].mods) continue;
            out.push(m);
        }
        if (out.failed()) return false;
        g.code = static_cast<Vec<MInst>&&>(out);
        for (uint32_t k = 0; k < nstart.size(); ++k) g.blk_start[k] = nstart[k];
        return true;
    }

    // Fixed registers overlapping [p, p + n) of class rc during [s, e]
    Vec<uint32_t> fixed_regs;
    bool fixed_conflict(Rc rc, uint32_t p, uint32_t n, uint32_t s, uint32_t e, uint32_t self) const {
        for (uint32_t v : fixed_regs) {
            const VReg& r = g.regs[v];
            if (v == self || r.rc != rc || start[v] == kNone) continue;
            const uint32_t f = static_cast<uint32_t>(r.fixed);
            if (f + r.size <= p || p + n <= f) continue;
            if (end[v] < s || e < start[v]) continue;
            return true;
        }
        return false;
    }

    // One linear scan; false with spilled set when registers ran out, ok cleared on failure. Registers of VGPR groups
    // are taken at their first def and given back after their last read, so a group can take over the registers of
    // the values copied into it and hand its results to the registers copied out of it.
    bool scan() {
        const uint32_t nv = static_cast<uint32_t>(g.regs.size());
        if (!phys.resize(nv) || !spilled.resize(nv) || !hint.resize(nv)) return g.ok = false;
        fixed_regs.clear();
        for (uint32_t v = 0; v < nv; ++v) {
            phys[v] = g.regs[v].fixed, spilled[v] = 0, hint[v] = kNone;
            if (g.regs[v].fixed >= 0 && !fixed_regs.push(v)) return g.ok = false;
        }
        // copies between single registers, out of and into groups
        struct GHint {
            uint32_t x;
            uint8_t k;
        };
        Vec<uint32_t> gfirst;
        Vec<GHint> glist;
        if (!gfirst.resize(nv + 1)) return g.ok = false;
        auto into = [&](const MInst& m) {
            return m.k == Mk::kCopy && m.d.k == Opd::kReg && split(m.d.v) && m.s[0].k == Opd::kReg && !m.s[0].off &&
                   g.regs[m.s[0].v].rc == Rc::kV && g.regs[m.s[0].v].size == 1;
        };
        for (const MInst& m : g.code) {
            if (m.k == Mk::kCopy && m.d.k == Opd::kReg && m.d.off == 0 && g.regs[m.d.v].size == 1 &&
                m.s[0].k == Opd::kReg && g.regs[m.s[0].v].rc == g.regs[m.d.v].rc)
                hint[m.d.v] = m.s[0].v | (static_cast<uint32_t>(m.s[0].off) << 24);
            if (into(m)) ++gfirst[m.d.v + 1];
        }
        for (uint32_t v = 0; v < nv; ++v) gfirst[v + 1] += gfirst[v];
        if (!glist.resize(gfirst[nv])) return g.ok = false;
        {
            Vec<uint32_t> fill;
            if (!fill.copy_from(gfirst)) return g.ok = false;
            for (const MInst& m : g.code)
                if (into(m)) glist[fill[m.d.v]++] = {m.s[0].v, m.d.off};
        }
        // order by start position (bucket sort)
        const uint32_t npos = static_cast<uint32_t>(g.code.size()) * 2u + 3u;
        Vec<uint32_t> first, order, relm;
        if (!first.resize(npos + 1) || !order.resize(nv) || !relm.resize(nv)) return g.ok = false;
        for (uint32_t& x : first) x = 0;
        uint32_t n = 0;
        for (uint32_t v = 0; v < nv; ++v)
            if (start[v] != kNone && g.regs[v].fixed < 0) ++first[start[v] + 1], ++n;
        for (uint32_t i = 0; i < npos; ++i) first[i + 1] += first[i];
        for (uint32_t v = 0; v < nv; ++v)
            if (start[v] != kNone && g.regs[v].fixed < 0) order[first[start[v]]++] = v;
        int32_t own_v[256], own_s[128], pend[256]; // pend: the group taking a VGPR when its owner gives it back
        for (int32_t& x : own_v) x = -1;
        for (int32_t& x : own_s) x = -1;
        for (int32_t& x : pend) x = -1;
        Vec<uint32_t> active;
        bool any_spill = false;
        auto cs = [&](uint32_t v, uint32_t k) { return split(v) ? cstart[cbase[v] + k] : start[v]; };
        auto ce = [&](uint32_t v, uint32_t k) { return split(v) ? cend[cbase[v] + k] : end[v]; };
        auto give = [&](uint32_t v, uint32_t k) {
            const uint32_t r = static_cast<uint32_t>(phys[v]) + k;
            if (g.regs[v].rc == Rc::kS) {
                own_s[r] = -1;
            } else if (own_v[r] == static_cast<int32_t>(v)) {
                own_v[r] = pend[r], pend[r] = -1;
            } else if (pend[r] == static_cast<int32_t>(v)) {
                pend[r] = -1;
            }
            relm[v] |= 1u << k;
        };
        auto release = [&](uint32_t v) {
            for (uint32_t k = 0; k < g.regs[v].size; ++k)
                if (!(relm[v] >> k & 1u)) give(v, k);
        };
        auto fits = [&](uint32_t v, uint32_t p) {
            const VReg& r = g.regs[v];
            const uint32_t limit = r.rc == Rc::kV ? v_limit : s_limit;
            const int32_t* own = r.rc == Rc::kV ? own_v : own_s;
            if (p % r.align || p + r.size > limit) return false;
            for (uint32_t k = 0; k < r.size; ++k) {
                const int32_t o = own[p + k];
                if (o < 0) continue;
                // a group may queue for a register given back before it writes it
                if (!split(v) || pend[p + k] >= 0) return false;
                const uint32_t ou = static_cast<uint32_t>(o);
                if (ce(ou, p + k - static_cast<uint32_t>(phys[ou])) >= cs(v, k)) return false;
            }
            return !fixed_conflict(r.rc, p, r.size, start[v], end[v], v);
        };
        auto place = [&](uint32_t v) {
            const VReg& r = g.regs[v];
            const uint32_t limit = r.rc == Rc::kV ? v_limit : s_limit;
            if (hint[v] != kNone) {
                const uint32_t hv = hint[v] & 0xFFFFFFu;
                if (hv < nv && phys[hv] >= 0 && !spilled[hv]) {
                    const uint32_t p = static_cast<uint32_t>(phys[hv]) + (hint[v] >> 24);
                    if (fits(v, p)) return static_cast<int32_t>(p);
                }
            }
            for (uint32_t i = gfirst[v]; i < gfirst[v + 1]; ++i) {
                const GHint& h = glist[i];
                if (phys[h.x] < static_cast<int32_t>(h.k) || spilled[h.x]) continue;
                const uint32_t p = static_cast<uint32_t>(phys[h.x]) - h.k;
                if (fits(v, p)) return static_cast<int32_t>(p);
            }
            for (uint32_t p = 0; p + r.size <= limit; p += r.align)
                if (fits(v, p)) return static_cast<int32_t>(p);
            return -1;
        };
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t v = order[i];
            for (uint32_t k = 0; k < active.size();) {
                const uint32_t a = active[k];
                for (uint32_t c = 0; c < g.regs[a].size; ++c)
                    if (!(relm[a] >> c & 1u) && ce(a, c) < start[v]) give(a, c);
                if (relm[a] == (g.regs[a].size >= 32 ? ~0u : (1u << g.regs[a].size) - 1u)) {
                    active[k] = active.back();
                    active.pop();
                } else {
                    ++k;
                }
            }
            const Rc rc = g.regs[v].rc;
            int32_t p = place(v);
            while (p < 0) {
                // spill the candidate whose interval reaches furthest
                uint32_t victim = kNone;
                auto cand = [&](uint32_t c) {
                    const VReg& r = g.regs[c];
                    return r.rc == rc && (r.flags & (kRegSpill | kRegRemat | kRegDemote)) && r.fixed < 0;
                };
                if (cand(v)) victim = v;
                uint32_t vk = kNone;
                for (uint32_t k = 0; k < active.size(); ++k) {
                    const uint32_t c = active[k];
                    if (cand(c) && (victim == kNone || end[c] > end[victim])) victim = c, vk = k;
                }
                if (victim == kNone) return g.ok = false;
                spilled[victim] = 1, any_spill = true;
                if (victim == v) break;
                release(victim);
                phys[victim] = -1;
                active[vk] = active.back();
                active.pop();
                p = place(v);
            }
            if (spilled[v]) continue;
            phys[v] = p;
            relm[v] = 0;
            int32_t* own = rc == Rc::kV ? own_v : own_s;
            for (uint32_t k = 0; k < g.regs[v].size; ++k) {
                const uint32_t r = static_cast<uint32_t>(p) + k;
                if (own[r] < 0) own[r] = static_cast<int32_t>(v);
                else pend[r] = static_cast<int32_t>(v);
            }
            if (!active.push(v)) return g.ok = false;
        }
        return !any_spill;
    }

    // Scratch V# and wave offset for spills, created on the first one
    void need_scratch(Vec<MInst>& pre0) {
        g.meta.uses_scratch = true;
        if (g.r_scr != kNone) return;
        g.r_scr = g.vreg(Rc::kS, 4, 4, kRegWhole);
        MInst m;
        m.k = Mk::kSmrd, m.op = kSmLoad4, m.d = R(g.r_scr), m.s[0] = R(g.r_tab), m.a = kGcnScratchDescDw * 4u;
        pre0.push(m);
        MInst w;
        w.k = Mk::kSopp, w.op = kPWait, w.a = 0x007Fu;
        pre0.push(w);
    }

    void spill_access(Vec<MInst>& out, bool store, Opd data, uint32_t byte) {
        Opd so = R(g.r_wave_off);
        if (byte >= 4096u) {
            const uint32_t t = g.vreg(Rc::kS);
            MInst a;
            a.k = Mk::kSop2, a.op = g.sop(kSAddU32), a.d = R(t), a.s[0] = so, a.s[1] = L(byte * 64u);
            out.push(a);
            so = R(t), byte = 0;
        }
        MInst m;
        m.k = Mk::kMubuf, m.op = g.sop(store ? kBufStore1 : kBufLoad1), m.a = byte;
        if (store) m.s[0] = data, m.fl = kFStore;
        else m.d = data, m.fl = kFEarly;
        m.s[2] = R(g.r_scr), m.s[3] = so;
        out.push(m);
        if (!store) {
            MInst w;
            w.k = Mk::kSopp, w.op = kPWait, w.a = 0x0F70u;
            out.push(w);
        }
    }

    uint32_t lane_reg(uint32_t l) {
        while (lane_regs.size() <= l / 64u) lane_regs.push(g.vreg(Rc::kV, 1, 1, kRegWhole));
        return lane_regs[l / 64u];
    }
    void lane_op(Vec<MInst>& out, bool write, uint32_t sreg, uint8_t off, uint32_t l) {
        MInst m;
        m.k = write ? Mk::kWritelane : Mk::kReadlane, m.a = l % 64u;
        if (write) m.d = R(lane_reg(l)), m.s[0] = R(sreg, off), m.fl = kFDefReads;
        else m.d = R(sreg, off), m.s[0] = R(lane_reg(l));
        out.push(m);
    }

    // Rewrites spilled registers: VGPRs to scratch slots, SGPRs to VGPR lanes, descriptors reloaded, uniform temps
    // demoted to VGPRs
    bool rewrite() {
        const uint32_t nv0 = static_cast<uint32_t>(g.regs.size());
        if (!slot.resize(nv0) || !lane.resize(nv0)) return false;
        Vec<uint8_t> sp;
        if (!sp.copy_from(spilled)) return false;
        bool any_mem = false;
        for (uint32_t v = 0; v < nv0; ++v) {
            if (!sp[v]) continue;
            VReg& r = g.regs[v];
            if (r.flags & kRegDemote) {
                r.rc = Rc::kV, r.flags = kRegSpill, sp[v] = 0;
                continue;
            }
            if (r.flags & kRegRemat) continue;
            any_mem = true;
            if (r.rc == Rc::kV) slot[v] = static_cast<int32_t>(nslots++);
            else lane[v] = static_cast<int32_t>(nlanes), nlanes += r.size;
        }
        Vec<MInst> pre0;
        bool vmem = false;
        for (uint32_t v = 0; v < nv0; ++v) vmem |= sp[v] && g.regs[v].rc == Rc::kV && !(g.regs[v].flags & kRegRemat);
        if (vmem) need_scratch(pre0);
        (void)any_mem;
        Vec<MInst> nc;
        Vec<uint32_t> nstart;
        if (!nstart.resize(g.blk_start.size())) return false;
        uint32_t b = 0;
        for (uint32_t i = 0; i <= g.code.size(); ++i) {
            while (b < g.blk_start.size() && g.blk_start[b] == i) {
                nstart[b] = static_cast<uint32_t>(nc.size());
                if (b == 0)
                    for (const MInst& m : pre0) nc.push(m);
                ++b;
            }
            if (i == g.code.size()) break;
            MInst m = g.code[i];
            Vec<MInst> post;
            // remat-spilled sources: reload the descriptor; memory-spilled: reload into a new register
            auto reload = [&](Opd& o) {
                if (o.k != Opd::kReg || o.v >= nv0 || !sp[o.v]) return;
                const uint32_t v = o.v;
                const VReg r = g.regs[v];
                const uint32_t t = g.vreg(r.rc, r.size, r.align);
                if (r.flags & kRegRemat) {
                    MInst ld = g.remat[r.remat];
                    ld.d = R(t);
                    nc.push(ld);
                    MInst w;
                    w.k = Mk::kSopp, w.op = kPWait, w.a = 0x007Fu;
                    nc.push(w);
                } else if (r.rc == Rc::kV) {
                    spill_access(nc, false, R(t), static_cast<uint32_t>(slot[v]) * 4u + g.scratch_lane);
                } else {
                    for (uint8_t k = 0; k < r.size; ++k) lane_op(nc, false, t, k, static_cast<uint32_t>(lane[v]) + k);
                }
                o.v = t;
            };
            const uint32_t d = def_of(m);
            const bool dspill = d != kNone && d < nv0 && sp[d];
            if (dspill && (g.regs[d].flags & kRegRemat)) continue; // the reloads replace the prologue load
            uint32_t dnew = kNone;
            if (dspill) {
                const VReg r = g.regs[d];
                dnew = g.vreg(r.rc, r.size, r.align);
                if (m.fl & kFDefReads) { // the old value is read too
                    Opd o = m.d;
                    reload(o);
                    MInst c;
                    c.k = Mk::kCopy;
                    for (uint8_t k = 0; k < r.size; ++k) c.d = R(dnew, k), c.s[0] = R(o.v, k), nc.push(c);
                }
            }
            for (Opd& o : m.s) reload(o);
            if (dspill) {
                const VReg r = g.regs[d];
                m.d.v = dnew;
                if (r.rc == Rc::kV) spill_access(post, true, R(dnew), static_cast<uint32_t>(slot[d]) * 4u + g.scratch_lane);
                else
                    for (uint8_t k = 0; k < r.size; ++k) lane_op(post, true, dnew, k, static_cast<uint32_t>(lane[d]) + k);
            }
            nc.push(m);
            for (const MInst& p : post) nc.push(p);
        }
        if (nc.failed() || g.regs.failed()) return false;
        g.code = static_cast<Vec<MInst>&&>(nc);
        for (uint32_t k = 0; k < nstart.size(); ++k) g.blk_start[k] = nstart[k];
        return true;
    }

    // Dead defs: instructions without other effects whose register result is not read (interpolated components
    // nobody uses, unread texture results), removed with their now dead sources until none is left
    bool dce() {
        for (bool again = true; again;) {
            again = false;
            if (!liveness()) return false;
            const uint32_t nb = static_cast<uint32_t>(g.blk_start.size());
            Vec<uint8_t> dead;
            Vec<uint32_t> live;
            if (!dead.resize(g.code.size()) || !live.resize(lout.words)) return false;
            for (uint32_t b = 0; b < nb; ++b) {
                for (size_t w = 0; w < lout.words; ++w) live[w] = lout.row(b)[w];
                for (uint32_t i = blk_end(b); i-- > g.blk_start[b];) {
                    const MInst& m = g.code[i];
                    const uint32_t d = def_of(m);
                    const bool pure = m.k == Mk::kValu || m.k == Mk::kCopy || m.k == Mk::kIntrp || m.k == Mk::kSmrd ||
                                      (m.k == Mk::kMimg && !(m.fl & (kFStore | kFAtom))) || m.k == Mk::kReadlane ||
                                      (m.k == Mk::kMubuf && !(m.fl & (kFStore | kFAtom)));
                    // single registers written into groups neither end nor start the group's life here
                    const bool part = d != kNone && g.regs[d].size > 1 && !whole_op(m, m.d);
                    if (pure && d != kNone && !part && g.regs[d].fixed < 0 && !(g.regs[d].flags & kRegWhole) &&
                        !(live[d / 32u] >> (d % 32u) & 1u)) {
                        dead[i] = 1, again = true;
                        continue;
                    }
                    if (d != kNone && !part && !(m.fl & kFDefReads)) bclr(live.data(), d);
                    for_uses(m, [&](uint32_t u) { bset(live.data(), u); });
                }
            }
            if (!again) break;
            Vec<MInst> out;
            Vec<uint32_t> nstart;
            if (!out.reserve(g.code.size()) || !nstart.resize(nb)) return false;
            uint32_t b = 0;
            for (uint32_t i = 0; i <= g.code.size(); ++i) {
                while (b < nb && g.blk_start[b] == i) nstart[b++] = static_cast<uint32_t>(out.size());
                if (i == g.code.size()) break;
                if (!dead[i]) out.push(g.code[i]);
            }
            if (out.failed()) return false;
            g.code = static_cast<Vec<MInst>&&>(out);
            for (uint32_t k = 0; k < nb; ++k) g.blk_start[k] = nstart[k];
        }
        return true;
    }

    bool run() {
        if (!dce()) return false;
        // spilled classes would carry their copies' short temps to memory too: spilling code allocates uncoalesced
        Vec<MInst> code0;
        Vec<uint32_t> blk0;
        Vec<VReg> regs0;
        if (!code0.copy_from(g.code) || !blk0.copy_from(g.blk_start) || !regs0.copy_from(g.regs)) return false;
        if (!liveness() || !coalesce()) return false;
        for (uint32_t round = 0; round < 8; ++round) {
            if (!liveness()) return false;
            if (scan()) break;
            if (!g.ok) return false;
            if (round == 0 && !code0.empty()) {
                g.code = static_cast<Vec<MInst>&&>(code0), g.regs = static_cast<Vec<VReg>&&>(regs0);
                if (!g.blk_start.copy_from(blk0) || !liveness()) return false;
                if (scan()) break;
            }
            if (!g.ok || !rewrite()) return false;
            if (round == 7) return false;
        }
        v_used = s_used = 0;
        for (uint32_t v = 0; v < g.regs.size(); ++v) {
            if (phys[v] < 0 || start[v] == kNone) continue;
            const uint32_t top = static_cast<uint32_t>(phys[v]) + g.regs[v].size;
            if (g.regs[v].rc == Rc::kV) v_used = top > v_used ? top : v_used;
            else s_used = top > s_used ? top : s_used;
        }
        return true;
    }
};

// --- encoding ---

struct Enc {
    Cg& g;
    Alloc& a;
    GcnShaderProg& p;
    Vec<uint32_t> words; // per instruction: encoded words, branches excluded
    Vec<uint32_t> wfirst, wcount;
    uint32_t pair = 0; // SGPR pair of long jumps
    bool long_used = false;

    uint32_t reg(const Opd& o) const { return static_cast<uint32_t>(a.phys[o.v]) + o.off; }
    // 9-bit source code; *lit receives a literal
    uint32_t src(const Opd& o, uint32_t* lit, bool* has_lit) const {
        switch (o.k) {
            case Opd::kReg: return g.regs[o.v].rc == Rc::kV ? 256u + reg(o) : reg(o);
            case Opd::kHw:  return o.v;
            case Opd::kLit: {
                const uint32_t c = inline_code(o.v);
                if (c != kNone) return c;
                *lit = o.v, *has_lit = true;
                return kLitCode;
            }
            default: return kInl0;
        }
    }
    uint32_t dcode(const Opd& o) const { return o.k == Opd::kReg ? reg(o) : o.v; }

    bool valu(const MInst& m) {
        const VOp op = static_cast<VOp>(m.op);
        const VDesc& v = vdesc(op);
        uint32_t lit = 0;
        bool has_lit = false;
        const uint32_t s0 = src(m.s[0], &lit, &has_lit), s1 = src(m.s[1], &lit, &has_lit),
                       s2 = src(m.s[2], &lit, &has_lit);
        const bool vi = g.vi();
        if (m.fl & kFCompr) {
            if (has_lit) return false;
            uint32_t op3 = 0;
            switch (v.fmt) {
                case kV1: op3 = vi ? 0x140u + v.vi : 0x180u + v.si; break;
                case kV2: op3 = (vi && (v.fl & kViV3)) ? v.vi : 0x100u + (vi ? v.vi : v.si); break;
                case kVC: op3 = vi ? v.vi : v.si; break;
                case kV3: op3 = vi ? v.vi : v.si; break;
            }
            uint8_t abs = 0, neg = 0;
            for (uint8_t i = 0; i < 3; ++i) {
                if (m.s[i].mods & kAbs) abs |= static_cast<uint8_t>(1u << i);
                if (m.s[i].mods & kNeg) neg |= static_cast<uint8_t>(1u << i);
            }
            const uint32_t clamp = (m.fl & kFClamp) ? 1u : 0u;
            const uint32_t d = v.fmt == kVC ? dcode(m.d) : reg(m.d);
            words.push(0xD0000000u | (vi ? (op3 << 16) | (clamp << 15) : (op3 << 17) | (clamp << 11)) |
                       (static_cast<uint32_t>(abs) << 8) | d);
            const bool two = v.fmt == kV1;
            words.push(s0 | (two ? 0u : s1 << 9) | ((v.fmt == kV3 || op == VOp::kCndmask) ? s2 << 18 : 0u) |
                       (static_cast<uint32_t>(neg) << 29));
            return true;
        }
        const uint32_t opc = vi ? v.vi : v.si;
        switch (v.fmt) {
            case kV1: words.push(0x7E000000u | (reg(m.d) << 17) | (opc << 9) | s0); break;
            case kV2: words.push((opc << 25) | (reg(m.d) << 17) | ((s1 - 256u) << 9) | s0); break;
            case kVC: words.push(0x7C000000u | (opc << 17) | ((s1 - 256u) << 9) | s0); break;
            default: return false;
        }
        if (v.fl & kLitK) {
            if (has_lit) return false;
            words.push(m.a);
        } else if (has_lit) {
            words.push(lit);
        }
        return true;
    }

    bool salu(const MInst& m) {
        uint32_t lit = 0;
        bool has_lit = false;
        const uint32_t s0 = src(m.s[0], &lit, &has_lit);
        if (m.k == Mk::kSop1) {
            words.push(0xBE800000u | (dcode(m.d) << 16) | (static_cast<uint32_t>(m.op) << 8) | s0);
        } else {
            uint32_t lit1 = 0;
            bool has1 = false;
            const uint32_t s1 = src(m.s[1], &lit1, &has1);
            if (has_lit && has1 && lit != lit1) return false;
            if (has1) lit = lit1, has_lit = true;
            words.push(0x80000000u | (static_cast<uint32_t>(m.op) << 23) | (dcode(m.d) << 16) | (s1 << 8) | s0);
        }
        if (has_lit) words.push(lit);
        return true;
    }

    bool encode(const MInst& m) {
        switch (m.k) {
            case Mk::kValu: return valu(m);
            case Mk::kSop1:
            case Mk::kSop2: return salu(m);
            case Mk::kCopy: {
                uint32_t lit = 0;
                bool has_lit = false;
                const uint32_t s = src(m.s[0], &lit, &has_lit);
                if (g.regs[m.d.v].rc == Rc::kV) {
                    if (s == 256u + reg(m.d)) return true;
                    words.push(0x7E000000u | (reg(m.d) << 17) | (1u << 9) | s); // v_mov_b32
                } else if (m.s[0].k == Opd::kReg && g.regs[m.s[0].v].rc == Rc::kV) {
                    words.push(0x7E000000u | (reg(m.d) << 17) | (2u << 9) | s); // v_readfirstlane_b32
                } else {
                    if (s == reg(m.d)) return true;
                    words.push(0xBE800000u | (reg(m.d) << 16) | (static_cast<uint32_t>(g.sop(kSMovB32)) << 8) | s);
                }
                if (has_lit) words.push(lit);
                return true;
            }
            case Mk::kSopp: words.push(0xBF800000u | (static_cast<uint32_t>(m.op) << 16) | (m.a & 0xFFFFu)); return true;
            case Mk::kSmrd: {
                const uint32_t d = reg(m.d), base = m.s[0].k == Opd::kReg ? reg(m.s[0]) : m.s[0].v;
                const bool imm = m.s[1].k == Opd::kNo;
                const uint32_t soff = imm ? 0u : reg(m.s[1]);
                if (g.vi()) {
                    words.push(0xC0000000u | (static_cast<uint32_t>(m.op) << 18) | (imm ? 1u << 17 : 0u) | (d << 6) |
                               (base >> 1));
                    words.push(imm ? m.a : soff);
                } else {
                    words.push(0xC0000000u | (static_cast<uint32_t>(m.op) << 22) | (d << 15) | ((base >> 1) << 9) |
                               (imm ? (1u << 8) | (m.a / 4u) : soff));
                }
                return true;
            }
            case Mk::kMubuf: {
                if (m.s[2].k == Opd::kNo) { // buffer_wbinvl1(_vol)
                    words.push(0xE0000000u | (static_cast<uint32_t>(m.op) << 18));
                    words.push(0u);
                    return true;
                }
                const bool st = m.fl & kFStore;
                const uint32_t vdata = st ? reg(m.s[0]) : reg(m.d);
                const uint32_t vaddr = m.s[1].k == Opd::kReg ? reg(m.s[1]) : 0u;
                uint32_t lit = 0;
                bool hl = false;
                const uint32_t soff = m.s[3].k == Opd::kNo ? kInl0 : src(m.s[3], &lit, &hl);
                if (hl || m.a >= 4096u) return false;
                const bool slc = m.fl & kFSlc; // SLC: bit 17 of the first dword on GFX8, bit 22 of the second before
                words.push(0xE0000000u | (static_cast<uint32_t>(m.op) << 18) | ((m.fl & (kFAtom | kFGlc)) ? 1u << 14 : 0u) |
                           ((m.fl & kFIdxen) ? 1u << 13 : 0u) | ((m.fl & kFOffen) ? 1u << 12 : 0u) |
                           (slc && g.vi() ? 1u << 17 : 0u) | m.a);
                words.push(vaddr | (vdata << 8) | ((reg(m.s[2]) >> 2) << 16) | (slc && !g.vi() ? 1u << 22 : 0u) | (soff << 24));
                return true;
            }
            case Mk::kMimg: { // stores: the data in s[3]; atomics return the old value (GLC)
                words.push(0xF0000000u | (static_cast<uint32_t>(m.op) << 18) | ((m.fl & kFDa) ? 1u << 14 : 0u) |
                           ((m.fl & kFAtom) ? 1u << 13 : 0u) | ((m.fl & kFUnorm) ? 1u << 12 : 0u) | ((m.a & 0xFu) << 8));
                const uint32_t ssamp = m.s[2].k == Opd::kReg ? reg(m.s[2]) >> 2 : 0u;
                const uint32_t vdata = (m.fl & kFStore) ? reg(m.s[3]) : reg(m.d);
                words.push(reg(m.s[0]) | (vdata << 8) | ((reg(m.s[1]) >> 2) << 16) | (ssamp << 21));
                return true;
            }
            case Mk::kExp: {
                const uint32_t prefix = g.vi() ? 0xC4000000u : 0xF8000000u;
                words.push(prefix | (m.b & 0xFu) | ((m.a & 0x3Fu) << 4) | ((m.fl & kFCompr) ? 1u << 10 : 0u) |
                           ((m.fl & kFDone) ? 1u << 11 : 0u) | ((m.fl & kFVm) ? 1u << 12 : 0u));
                uint32_t w = 0;
                for (uint8_t i = 0; i < 4; ++i)
                    if (m.s[i].k == Opd::kReg) w |= reg(m.s[i]) << (8 * i);
                words.push(w);
                return true;
            }
            case Mk::kDs: { // ADDR, DATA0, DATA1, VDST
                const uint32_t sh = g.vi() ? 17u : 18u;
                words.push(0xD8000000u | (static_cast<uint32_t>(m.op) << sh) | m.a);
                uint32_t w = reg(m.s[0]);
                for (uint8_t i = 1; i < 3; ++i)
                    if (m.s[i].k == Opd::kReg) w |= reg(m.s[i]) << (8 * i);
                if (m.d.k == Opd::kReg) w |= reg(m.d) << 24;
                words.push(w);
                return true;
            }
            case Mk::kIntrp: {
                const uint32_t prefix = g.vi() ? 0xD4000000u : 0xC8000000u;
                const uint32_t vsrc = m.s[0].k == Opd::kReg ? reg(m.s[0]) : 2u; // P0 for v_interp_mov
                words.push(prefix | (reg(m.d) << 18) | ((static_cast<uint32_t>(m.op) & 3u) << 16) |
                           ((m.a & 0x3Fu) << 10) | ((m.b & 3u) << 8) | vsrc);
                return true;
            }
            case Mk::kReadlane:
            case Mk::kWritelane: {
                const bool rd = m.k == Mk::kReadlane;
                const uint32_t d = reg(m.d), s = rd ? 256u + reg(m.s[0]) : reg(m.s[0]), lanec = 128u + m.a;
                if (g.vi()) {
                    words.push(0xD0000000u | ((rd ? 0x289u : 0x28Au) << 16) | d);
                    words.push(s | (lanec << 9));
                } else {
                    words.push(((rd ? 1u : 2u) << 25) | (d << 17) | (lanec << 9) | s);
                }
                return true;
            }
            case Mk::kBranch:
            case Mk::kLabel:
                return true;
        }
        return false;
    }

    // VALU writing an SGPR, read by memory instructions within 5 wait states (SI-VI hazard)
    static bool valu_sdst(const Cg& g, const MInst& m) {
        if (m.k == Mk::kReadlane) return true;
        if (m.k == Mk::kCopy) return g.regs[m.d.v].rc == Rc::kS && m.s[0].k == Opd::kReg && g.regs[m.s[0].v].rc == Rc::kV;
        return m.k == Mk::kValu && vdesc(static_cast<VOp>(m.op)).fmt == kVC && m.d.k == Opd::kReg;
    }

    bool run() {
        const uint32_t n = static_cast<uint32_t>(g.code.size());
        if (!wfirst.resize(n) || !wcount.resize(n)) return false;
        Vec<uint8_t> nop_after;
        if (!nop_after.resize(n)) return false;
        for (uint32_t i = 0; i < n; ++i) {
            nop_after[i] = 0;
            if (!valu_sdst(g, g.code[i])) continue;
            for (uint32_t j = i + 1, seen = 0; j < n && seen < 5; ++j) {
                const Mk k = g.code[j].k;
                if (k == Mk::kLabel) continue;
                if (k == Mk::kSmrd || k == Mk::kMubuf || k == Mk::kMimg) { nop_after[i] = 1; break; }
                ++seen;
            }
        }
        // exports (and SI buffer stores) read their VGPRs after issue: writes to them wait for expcnt(0) first
        uint64_t exp_busy[4] = {};
        auto busy_range = [&](const Opd& o, bool set) {
            if (o.k != Opd::kReg || g.regs[o.v].rc != Rc::kV) return false;
            const uint32_t first = static_cast<uint32_t>(a.phys[o.v]), last = first + g.regs[o.v].size;
            bool hit = false;
            for (uint32_t r = first; r < last && r < 256u; ++r) {
                hit |= exp_busy[r >> 6] >> (r & 63u) & 1u;
                if (set) exp_busy[r >> 6] |= 1ull << (r & 63u);
            }
            return hit;
        };
        for (uint32_t i = 0; i < n; ++i) {
            wfirst[i] = static_cast<uint32_t>(words.size());
            const MInst& mi = g.code[i];
            const bool any = exp_busy[0] | exp_busy[1] | exp_busy[2] | exp_busy[3];
            if (any && (mi.k == Mk::kLabel || mi.k == Mk::kBranch || (mi.k != Mk::kExp && busy_range(mi.d, false)))) {
                words.push(0xBF8C0000u | 0x0F0Fu); // s_waitcnt expcnt(0)
                exp_busy[0] = exp_busy[1] = exp_busy[2] = exp_busy[3] = 0;
            }
            if (mi.k == Mk::kExp)
                for (uint8_t k = 0; k < 4; ++k) busy_range(mi.s[k], true);
            if (mi.k == Mk::kMubuf && (mi.fl & kFStore) && g.gen == GcnGen::kSi) busy_range(mi.s[0], true);
            if (!encode(g.code[i])) return false;
            if (nop_after[i]) words.push(0xBF800000u | 4u); // s_nop 4
            wcount[i] = static_cast<uint32_t>(words.size()) - wfirst[i];
        }
        if (words.failed()) return false;
        // branch relaxation
        Vec<uint8_t> lng;
        Vec<uint32_t> pos, lpos;
        if (!lng.resize(n) || !pos.resize(n + 1) || !lpos.resize(g.label_blk.size())) return false;
        for (uint8_t& x : lng) x = 0;
        auto bsize = [&](uint32_t i) {
            if (g.code[i].k != Mk::kBranch) return wcount[i];
            if (!lng[i]) return 1u;
            return g.code[i].op == kPBranch ? 5u : 6u;
        };
        for (bool changed = true; changed;) {
            changed = false;
            uint32_t at = 0;
            for (uint32_t i = 0; i < n; ++i) {
                pos[i] = at;
                if (g.code[i].k == Mk::kLabel) lpos[g.code[i].a] = at;
                at += bsize(i);
            }
            pos[n] = at;
            for (uint32_t i = 0; i < n; ++i) {
                if (g.code[i].k != Mk::kBranch || lng[i]) continue;
                const int64_t rel = static_cast<int64_t>(lpos[g.code[i].a]) - pos[i] - 1;
                if (rel < -32768 || rel > 32767) lng[i] = 1, changed = true, long_used = true;
            }
        }
        for (uint32_t i = 0; i < n; ++i) {
            const MInst& m = g.code[i];
            if (m.k != Mk::kBranch) {
                for (uint32_t k = 0; k < wcount[i]; ++k) p.emit(words[wfirst[i] + k]);
                continue;
            }
            const uint32_t target = lpos[m.a];
            if (!lng[i]) {
                const int32_t rel = static_cast<int32_t>(target) - static_cast<int32_t>(pos[i]) - 1;
                p.emit(0xBF800000u | (static_cast<uint32_t>(m.op) << 16) | static_cast<uint16_t>(rel));
                continue;
            }
            uint32_t at = pos[i];
            if (m.op != kPBranch) { // inverted condition skips the long jump
                const uint16_t inv = m.op == kPExecz ? kPExecnz : kPExecz;
                p.emit(0xBF800000u | (static_cast<uint32_t>(inv) << 16) | 5u);
                ++at;
            }
            // s_getpc_b64 gives the address after itself
            const int64_t off = (static_cast<int64_t>(target) - (at + 1)) * 4;
            p.emit(0xBE800000u | (pair << 16) | (static_cast<uint32_t>(g.sop(kSGetpc)) << 8));
            p.emit(0x80000000u | (static_cast<uint32_t>(g.sop(kSAddU32)) << 23) | (pair << 16) | (kLitCode << 8) | pair);
            p.emit(static_cast<uint32_t>(off));
            p.emit(0x80000000u | (static_cast<uint32_t>(g.sop(kSAddcU32)) << 23) | ((pair + 1) << 16) |
                   ((off < 0 ? 193u : kInl0) << 8) | (pair + 1));
            p.emit(0xBE800000u | (static_cast<uint32_t>(g.sop(kSSetpc)) << 8) | pair);
        }
        return !p.overflow;
    }
};

// Shifts blocks after pos when instructions are inserted there (pos inside block 0)
bool insert_at(Cg& g, uint32_t pos, const Vec<MInst>& ins) {
    if (ins.empty()) return true;
    Vec<MInst> nc;
    if (!nc.reserve(g.code.size() + ins.size())) return false;
    for (uint32_t i = 0; i < pos; ++i) nc.push(g.code[i]);
    for (const MInst& m : ins) nc.push(m);
    for (uint32_t i = pos; i < g.code.size(); ++i) nc.push(g.code[i]);
    for (uint32_t b = 1; b < g.blk_start.size(); ++b)
        if (g.blk_start[b] >= pos) g.blk_start[b] += static_cast<uint32_t>(ins.size());
    g.code = static_cast<Vec<MInst>&&>(nc);
    return true;
}

// CS inputs: local ids in v0..v2 (TIDIG_COMP_CNT), TGID X / Y / Z after the user SGPRs, workgroup counts at s[6:7]
// HS (radeonsi GFX6-8): v0 patch id, v1 rel patch (bits 0-7) and invocation (8-12). The per-vertex inputs in LDS
// slots in input order; the per-vertex outputs the HS reads back, then the patch outputs and levels in LDS slots
// after the inputs of all patches (s7): patch p's outputs at s7 + p * (output vertices * vertex stride + patch slots)
bool tcs_prologue(Cg& g, GcnPipeShader& meta, const GcnCgOpts& o) {
    const S::Module& ir = g.ir;
    const uint32_t n_in = static_cast<uint32_t>(ir.inputs.size()), n_out = static_cast<uint32_t>(ir.outputs.size());
    if (!ir.patch_vertices || ir.patch_vertices > S::kMaxPatchVertices) return false;
    g.r_vtab = g.fixed(Rc::kS, 0, 2);
    g.regs[g.r_vtab].flags = kRegWhole;
    g.sop1(kSMovB32, H(kM0), H(inline_int(-1))); // no DS address clamp
    g.sop1(kSMovB64, R(g.r_live), H(kExec));
    g.sop1(kSMovB64, R(g.r_run), H(kExec));
    const uint32_t ids = g.fixed(Rc::kV, 1);
    g.r_rp = g.vreg(Rc::kV, 1, 1, kRegSpill), g.r_inv = g.vreg(Rc::kV, 1, 1, kRegSpill);
    g.valu(VOp::kAnd, R(g.r_rp), L(0xFFu), R(ids));
    g.valu(VOp::kBfeU, R(g.r_inv), R(ids), H(128u + 8u), H(128u + 5u));
    if (!g.tess_slot.resize(n_in) || !g.out_lds.resize(n_out)) return false;
    uint32_t slots = 0;
    for (uint32_t i = 0; i < n_in; ++i) {
        const S::Io& in = ir.inputs[i];
        g.tess_slot[i] = -1;
        if (!S::prim_input(in.sem)) {
            g.tess_slot[i] = static_cast<int32_t>(slots++);
            continue;
        }
        const Opd v = in.sem == S::Sem::kPrimitiveId ? R(g.fixed(Rc::kV, 0)) : in.sem == S::Sem::kInvocationId ? R(g.r_inv)
                      : in.sem == S::Sem::kPatchVertices ? R(g.r_lay, 5) : Opd{};
        if (v.k == Opd::kNo) return false;
        meta.uses_tess_primid |= in.sem == S::Sem::kPrimitiveId;
        g.copy(R(g.io_reg(g.in_vr, i, 0)), v);
        for (uint8_t c = 1; c < 4; ++c) g.copy(R(g.io_reg(g.in_vr, i, c)), H(kInl0));
    }
    uint32_t vslots = 0, pslots = 0;
    for (uint32_t i = 0; i < n_out; ++i) {
        g.out_lds[i] = -1;
        if (S::patch_io(ir.outputs[i].sem)) {
            g.out_lds[i] = static_cast<int32_t>(pslots++);
            continue;
        }
        bool read = false;
        for (const S::Inst& x : ir.code)
            for (const S::Src& sr : x.src) read |= sr.file == S::File::kOutput && sr.index == i;
        if (read) g.out_lds[i] = static_cast<int32_t>(vslots++);
    }
    g.in_stride = slots ? slots * 16u + 4u : 0u; // a dword more against LDS bank conflicts (radeonsi)
    g.out_vstride = vslots * 16u, g.out_patch_off = ir.patch_vertices * g.out_vstride;
    meta.lds_in_stride = static_cast<uint16_t>(g.in_stride), meta.lds_out_vtx = static_cast<uint16_t>(g.out_vstride);
    meta.lds_out_patch = static_cast<uint16_t>(g.out_patch_off + pslots * 16u);
    meta.hs_out_cp = ir.patch_vertices, meta.hs_domain = o.tes_domain;
    meta.tess_vtx_slots = static_cast<uint8_t>(o.tes_vtx_n), meta.tess_patch_slots = static_cast<uint8_t>(o.tes_patch_n);
    if (o.tes_vtx_n > 255u || o.tes_patch_n > 255u || o.tes_domain > static_cast<uint8_t>(S::Domain::kIsolines)) return false;
    g.r_inb = g.vreg(Rc::kV, 1, 1, kRegSpill), g.r_ob = g.vreg(Rc::kV, 1, 1, kRegSpill), g.r_ovb = g.vreg(Rc::kV, 1, 1, kRegSpill);
    const Opd t = g.tv(), u = g.tv();
    g.valu(VOp::kMulLoU, R(g.r_inb), R(g.r_lay, 0), R(g.r_rp));
    g.valu(VOp::kMulLoU, t, L(meta.lds_out_patch), R(g.r_rp));
    g.valu(VOp::kAddI, R(g.r_ob), R(g.r_lay, 1), t);
    g.valu(VOp::kMulLoU, u, L(g.out_vstride), R(g.r_inv));
    g.valu(VOp::kAddI, R(g.r_ovb), u, R(g.r_ob));
    return true;
}

// TES as VS or ES: v0, v1 u and v, v2 rel patch, v3 patch id; per-vertex inputs at offchip slots in input order,
// patch inputs (levels included) at patch slots in input order
bool tes_prologue(Cg& g, GcnPipeShader& meta, bool primid, uint32_t& hw_vgprs) {
    const S::Module& ir = g.ir;
    const uint32_t n_in = static_cast<uint32_t>(ir.inputs.size());
    g.r_vtab = g.fixed(Rc::kS, 0, 2);
    g.regs[g.r_vtab].flags = kRegWhole;
    g.r_off = g.vreg(Rc::kS, 4, 4, kRegWhole);
    MInst m;
    m.k = Mk::kSmrd, m.op = kSmLoad4, m.d = R(g.r_off), m.s[0] = R(g.r_vtab), m.a = kGcnVtxTessOff;
    g.put(m);
    g.sop1(kSMovB64, R(g.r_live), H(kExec));
    g.sop1(kSMovB64, R(g.r_run), H(kExec));
    g.r_rp = g.vreg(Rc::kV, 1, 1, kRegSpill), g.r_pvb = g.vreg(Rc::kV, 1, 1, kRegSpill);
    g.copy(R(g.r_rp), R(g.fixed(Rc::kV, 2)));
    const Opd t = g.tv();
    g.valu(VOp::kMulLoU, t, R(g.r_lay, 3), R(g.r_rp));
    g.valu(VOp::kLshlrev, R(g.r_pvb), H(128u + 4u), t);
    if (!g.tess_slot.resize(n_in)) return false;
    uint32_t vslots = 0, pslots = 0;
    auto pid = [&]() {
        meta.tes_primid = meta.uses_tess_primid = true, hw_vgprs = 4u;
        return R(g.fixed(Rc::kV, 3));
    };
    for (uint32_t i = 0; i < n_in; ++i) {
        const S::Io& in = ir.inputs[i];
        g.tess_slot[i] = -1;
        if (S::patch_io(in.sem)) {
            g.tess_slot[i] = static_cast<int32_t>(pslots++);
            continue;
        }
        if (!S::prim_input(in.sem)) {
            g.tess_slot[i] = static_cast<int32_t>(vslots++);
            continue;
        }
        Opd v[4] = {H(kInl0), H(kInl0), H(kInl0), H(kInl0)};
        if (in.sem == S::Sem::kTessCoord) {
            v[0] = R(g.fixed(Rc::kV, 0)), v[1] = R(g.fixed(Rc::kV, 1));
            if (ir.domain == S::Domain::kTriangles) {
                const Opd s = g.tv(), w = g.tv();
                g.valu(VOp::kAddF, s, v[0], v[1]);
                g.valu(VOp::kSubF, w, H(kInlF1), s);
                v[2] = w;
            }
        } else if (in.sem == S::Sem::kPrimitiveId) {
            v[0] = pid();
        } else if (in.sem == S::Sem::kPatchVertices) {
            v[0] = R(g.r_lay, 3);
        } else {
            return false;
        }
        for (uint8_t c = 0; c < 4; ++c) g.copy(R(g.io_reg(g.in_vr, i, c)), v[c]);
    }
    if (primid) {
        g.r_vsprim = g.vreg(Rc::kV);
        g.copy(R(g.r_vsprim), pid());
    }
    meta.tess_vtx_slots = static_cast<uint8_t>(vslots), meta.tess_patch_slots = static_cast<uint8_t>(pslots);
    g.wait_lgkm();
    return vslots <= 255u && pslots <= 255u;
}

// HS end (ac_nir hs_finale): after a barrier every invocation stores its vertex's outputs that the TES reads to their
// offchip slots, invocation 0 of each patch the patch outputs from LDS, the GFX6-8 dynamic control word (patch 0 of
// the workgroup) and the tess factors to the TF ring at 4 + rel patch * factors * 4: outer then inner levels,
// isolines with their two outer levels swapped
bool tcs_epilogue(Cg& g, const GcnCgOpts& o) {
    const S::Module& ir = g.ir;
    const uint32_t n_out = static_cast<uint32_t>(ir.outputs.size());
    auto find = [&](S::Sem sem, uint8_t index) {
        for (uint32_t i = 0; i < n_out; ++i)
            if (ir.outputs[i].sem == sem && ir.outputs[i].index == index) return static_cast<int32_t>(i);
        return -1;
    };
    g.sopp(kPWait, 0x007Fu); // lgkmcnt(0): the LDS writes before the barrier
    g.sopp(kPBarrier);
    const Opd off = g.smrd(kSmLoad4, R(g.r_vtab), 0u, 4), tf = g.smrd(kSmLoad4, R(g.r_vtab), 16u, 4);
    g.wait_lgkm();
    const Opd vv = g.tv(), vt = g.tv(), vb = g.tv();
    g.valu(VOp::kMulLoU, vt, L(ir.patch_vertices), R(g.r_rp));
    g.valu(VOp::kAddI, vb, vt, R(g.r_inv));
    g.valu(VOp::kLshlrev, vv, H(128u + 4u), vb);
    for (uint32_t k = 0; k < o.tes_vtx_n; ++k) {
        const int32_t i = find(o.tes_vtx[k].sem, o.tes_vtx[k].index);
        if (i < 0 || S::patch_io(o.tes_vtx[k].sem)) continue;
        const Opd t = g.ts(), so = g.ts();
        g.sop2(kSMulI32, t, R(g.r_lay, 2), L(k));
        g.sop2(kSAddU32, so, t, R(g.r_oc));
        for (uint8_t c = 0; c < 4; ++c)
            g.mubuf(kBufStore1, R(g.io_reg(g.out_vr, static_cast<uint32_t>(i), c)), vv, off, so, c * 4u,
                    static_cast<uint16_t>(kFStore | kFOffen | kFGlc));
    }
    const Opd save = R(g.vreg(Rc::kS, 2, 2)), is0 = R(g.vreg(Rc::kS, 2, 2));
    const uint32_t skip = g.new_label();
    g.valu(VOp::kCmpEqU, is0, H(kInl0), R(g.r_inv));
    g.sop1(kSMovB64, save, H(kExec));
    g.sop2(kSAndB64, H(kExec), H(kExec), is0);
    g.branch(kPExecz, skip);
    auto lds_vec = [&](int32_t i, uint8_t n, Opd* v) { // patch output i from LDS, 0 when there is none
        for (uint8_t c = 0; c < n; ++c) {
            if (i < 0 || g.out_lds[static_cast<uint32_t>(i)] < 0) {
                v[c] = g.vgpr(H(kInl0));
                continue;
            }
            v[c] = g.tv();
            g.ds(kDsRead, v[c], R(g.r_ob), {}, g.out_patch_off + static_cast<uint32_t>(g.out_lds[static_cast<uint32_t>(i)]) * 16u + c * 4u);
        }
        g.wait_lgkm();
    };
    const Opd pv = g.tv();
    g.valu(VOp::kLshlrev, pv, H(128u + 4u), R(g.r_rp));
    for (uint32_t k = 0; k < o.tes_patch_n; ++k) {
        const int32_t i = find(o.tes_patch[k].sem, o.tes_patch[k].index);
        if (i < 0 || !S::patch_io(o.tes_patch[k].sem)) continue;
        Opd v[4];
        lds_vec(i, 4, v);
        const Opd t = g.ts(), u = g.ts(), so = g.ts();
        g.sop2(kSMulI32, t, R(g.r_lay, 4), L(k));
        g.sop2(kSAddU32, u, t, R(g.r_lay, 3));
        g.sop2(kSAddU32, so, u, R(g.r_oc));
        for (uint8_t c = 0; c < 4; ++c) g.mubuf(kBufStore1, v[c], pv, off, so, c * 4u, static_cast<uint16_t>(kFStore | kFOffen | kFGlc));
    }
    const S::Domain dom = static_cast<S::Domain>(o.tes_domain);
    const uint8_t no = static_cast<uint8_t>(S::outer_levels(dom)), ni = dom == S::Domain::kTriangles ? 1u : dom == S::Domain::kQuads ? 2u : 0u;
    Opd f[6];
    lds_vec(find(S::Sem::kTessOuter, 0), no, f);
    if (ni) lds_vec(find(S::Sem::kTessInner, 0), ni, f + no);
    if (dom == S::Domain::kIsolines) {
        const Opd t = f[0];
        f[0] = f[1], f[1] = t;
    }
    const Opd p0 = R(g.vreg(Rc::kS, 2, 2)), s0 = R(g.vreg(Rc::kS, 2, 2));
    g.valu(VOp::kCmpEqU, p0, H(kInl0), R(g.r_rp));
    g.sop1(kSMovB64, s0, H(kExec));
    g.sop2(kSAndB64, H(kExec), H(kExec), p0);
    g.mubuf(kBufStore1, g.vgpr(L(0x80000000u)), {}, tf, R(g.r_tf), 0u, static_cast<uint16_t>(kFStore | kFGlc));
    g.sop1(kSMovB64, H(kExec), s0);
    const Opd fo = g.tv();
    g.valu(VOp::kMulLoU, fo, L((no + ni) * 4u), R(g.r_rp));
    for (uint8_t j = 0; j < no + ni; ++j)
        g.mubuf(kBufStore1, f[j], fo, tf, R(g.r_tf), 4u + j * 4u, static_cast<uint16_t>(kFStore | kFOffen | kFGlc));
    g.place_label(skip);
    g.sop1(kSMovB64, H(kExec), save);
    return g.ok;
}

bool cs_prologue(Cg& g, GcnPipeShader& meta, uint32_t& hw_vgprs) {
    const S::Module& ir = g.ir;
    const uint32_t* ls = ir.local_size;
    if (!ls[0] || !ls[1] || !ls[2] || ls[0] > 1024u || ls[1] > 1024u || ls[2] > 64u ||
        uint64_t{ls[0]} * ls[1] * ls[2] > 1024u)
        return false;
    for (uint8_t c = 0; c < 3; ++c) meta.local_size[c] = ls[c];
    g.r_sbuf = g.fixed(Rc::kS, 4, 2);
    g.r_ngrp = g.fixed(Rc::kS, 6, 2);
    g.r_img = g.fixed(Rc::kS, 8, 2);
    g.regs[g.r_sbuf].flags = kRegWhole; // descriptor reloads may come after the last use seen now
    g.regs[g.r_img].flags = kRegWhole;
    if (ir.images.size() > kGcnMaxImages) return false;
    meta.img_count = static_cast<uint32_t>(ir.images.size());
    for (uint32_t i = 0; i < meta.img_count; ++i) meta.img_units[i] = ir.images[i].unit;
    uint32_t tgid[3];
    for (uint8_t c = 0; c < 3; ++c) tgid[c] = g.fixed(Rc::kS, kGcnCsUserSgprs + c);
    g.sop1(kSMovB32, H(kM0), H(inline_int(-1))); // no DS address clamp
    g.sop1(kSMovB64, R(g.r_live), H(kExec));
    g.sop1(kSMovB64, R(g.r_run), H(kExec));
    const uint32_t n_in = static_cast<uint32_t>(ir.inputs.size());
    bool need_tid = false;
    for (uint32_t i = 0; i < n_in; ++i) {
        const S::Sem s = ir.inputs[i].sem;
        need_tid |= s == S::Sem::kLocalId || s == S::Sem::kGlobalId || s == S::Sem::kLocalIndex;
    }
    uint8_t comps = 1;
    for (uint8_t c = 0; c < 3; ++c)
        if (need_tid && ls[c] > 1u) comps = static_cast<uint8_t>(c + 1u);
    meta.tid_comps = comps;
    hw_vgprs = comps;
    Opd tid[3];
    for (uint8_t c = 0; c < 3; ++c) tid[c] = need_tid && ls[c] > 1u ? R(g.fixed(Rc::kV, c)) : L(0);
    Opd ng;
    for (uint32_t i = 0; i < n_in; ++i) {
        const S::Sem sem = ir.inputs[i].sem;
        for (uint8_t c = 0; c < 4; ++c) {
            const Opd d = R(g.io_reg(g.in_vr, i, c));
            if (c == 3 || (sem == S::Sem::kLocalIndex && c > 0)) {
                g.copy(d, L(0));
                continue;
            }
            switch (sem) {
                case S::Sem::kLocalId: g.copy(d, tid[c]); break;
                case S::Sem::kGroupId: g.copy(d, R(tgid[c])); break;
                case S::Sem::kNumGroups:
                    if (ng.k == Opd::kNo) ng = g.smrd(kSmLoad4, R(g.r_ngrp), 0, 4), g.wait_lgkm();
                    g.copy(d, R(ng.v, c));
                    break;
                case S::Sem::kGlobalId: {
                    if (ls[c] == 1u) {
                        g.copy(d, R(tgid[c]));
                        break;
                    }
                    const Opd base = g.ts();
                    g.sop2(kSMulI32, base, R(tgid[c]), L(ls[c]));
                    g.valu(VOp::kAddI, d, base, tid[c]);
                    break;
                }
                case S::Sem::kLocalIndex: { // x + X * y + X * Y * z
                    Opd r = tid[0];
                    for (uint8_t k = 1; k < 3; ++k) {
                        if (ls[k] == 1u) continue;
                        const Opd t = g.tv(), sum = g.tv();
                        g.valu(VOp::kMulLoU, t, L(k == 1 ? ls[0] : ls[0] * ls[1]), tid[k]);
                        g.valu(VOp::kAddI, sum, t, r);
                        r = sum;
                    }
                    g.copy(d, r);
                    break;
                }
                default: return false;
            }
        }
    }
    return g.ok;
}

} // namespace

bool gcn_compile_pipe_shader(GcnGen gen, const gpu::shader::Module& ir,
                             GcnShaderProg& out_prog, GcnPipeShader& out_meta,
                             GcnCgOpts opts) {
    out_prog = GcnShaderProg{};
    out_prog.gen = gen;
    out_meta = GcnPipeShader{};
    out_meta.stage = ir.stage;
    out_meta.color0_all = (ir.stage == S::Stage::kFragment && ir.color0_all);
    out_meta.early_depth = ir.stage == S::Stage::kFragment && ir.early_depth;
    out_meta.exp_f32 = opts.exp_f32;
    out_meta.rt_count = opts.rt_count;
    out_meta.col_fmt = opts.col_fmt;
    out_meta.raster = opts.raster, out_meta.clamp_mask = opts.clamp_mask, out_meta.dual_src = opts.dual_src;
    out_meta.samples = opts.samples, out_meta.per_sample = ir.stage == S::Stage::kFragment && S::per_sample(ir);

    Cg g(gen, ir, out_meta, opts);
    const uint32_t n_in = static_cast<uint32_t>(ir.inputs.size()), n_out = static_cast<uint32_t>(ir.outputs.size());
    if (!g.temp_vr.resize(ir.temps * 4u) || !g.in_vr.resize(n_in * 4u) || !g.out_vr.resize(n_out * 4u) ||
        !g.uniform.resize(ir.temps * 4u) || !g.temp_arr.resize(ir.temps))
        return false;
    for (uint32_t& x : g.temp_vr) x = kNone;
    for (uint32_t& x : g.in_vr) x = kNone;
    for (uint32_t& x : g.out_vr) x = kNone;
    if (!find_arrays(g)) return false;
    find_uniform(g);
    g.new_block();

    // User SGPRs (VS: s[0:1] vtab, s[2:3] cb, s[4:5] tex, s6 base_instance; FS: s[0:1] tex, s[2:3] cb, s6 prim_mask;
    // CS: kGcnCsUserSgprs), then the scratch wave offset (SPI system SGPR after the user SGPRs and CS TGIDs)
    const uint32_t v_inputs = g.vs ? 1u : g.gs ? 8u : g.tes ? 3u : 2u;
    uint32_t hw_vgprs = v_inputs;
    // VS stream output: the system SGPRs streamout config, write index and a buffer offset each follow the user ones;
    // ES: es2gs offset; GS: gs2vs offset and wave id. The TES runs in the VS or ES stage as a vertex shader would,
    // with the offchip offset after the stream output SGPRs, or before an unused one and the es2gs offset (ES)
    const bool vtx = g.vs || g.tes, ls = g.vs && opts.ls;
    const bool es = vtx && opts.es, copy = g.vs && opts.gs_copy_max, vs_primid = vtx && !es && !copy && !ls && opts.vs_primid;
    out_meta.vs_primid = vs_primid;
    const bool edge = g.vs && !es && !copy && !ls && opts.edge_flag;
    out_meta.edge_flag = edge;
    uint32_t r_edge = kNone;
    const gpu::pipe::StreamOut* so = vtx && !es && !ls && opts.so && opts.so->nbuf ? opts.so : nullptr;
    const uint32_t ub = g.tes ? kGcnTesUserSgprs : kGcnVsUserSgprs; // first system SGPR of the VS and ES stages
    const uint32_t hw_sgprs = g.cs    ? kGcnCsSgprs
                              : g.tcs ? kGcnHsUserSgprs + 3u
                              : so    ? ub + 2u + so->nbuf + (g.tes ? 1u : 0u) + 1u
                              : es    ? ub + (g.tes ? 3u : 1u) + 1u
                              : g.gs  ? kGcnGsUserSgprs + 3u
                              : g.tes ? ub + 2u
                                      : 8u;
    const uint32_t es2gs_sgpr = g.tes ? ub + 2u : ub;
    if (g.tes) g.r_oc = g.fixed(Rc::kS, es ? ub : so ? ub + 2u + so->nbuf : ub);
    if (g.tcs) g.r_oc = g.fixed(Rc::kS, kGcnHsUserSgprs), g.r_tf = g.fixed(Rc::kS, kGcnHsUserSgprs + 1u);
    if (g.tcs || g.tes) {
        g.r_lay = g.fixed(Rc::kS, 6, static_cast<uint8_t>(g.tcs ? 6u : 4u));
        g.regs[g.r_lay].flags = kRegWhole, g.regs[g.r_oc].flags = kRegWhole;
        if (g.tcs) g.regs[g.r_tf].flags = kRegWhole;
    }
    out_meta.es = es, out_meta.gs_copy = copy, out_meta.ls = ls, out_meta.hs = g.tcs;
    g.r_cb = g.fixed(Rc::kS, 2, 2);
    g.r_tab = g.fixed(Rc::kS, g.cs || g.fs ? 0u : 4u, 2);
    g.r_wave_off = g.fixed(Rc::kS, hw_sgprs - 1u);
    g.regs[g.r_wave_off].flags = kRegWhole;
    g.regs[g.r_cb].flags = kRegWhole; // descriptor reloads may come after the last use seen now
    g.regs[g.r_tab].flags = kRegWhole;
    g.r_live = g.vreg(Rc::kS, 2, 2, kRegSpill);
    g.r_run = g.vreg(Rc::kS, 2, 2, kRegSpill);
    if (!g.arrays.empty()) {
        g.r_scr = g.vreg(Rc::kS, 4, 4, kRegWhole);
        MInst m;
        m.k = Mk::kSmrd, m.op = kSmLoad4, m.d = R(g.r_scr), m.s[0] = R(g.r_tab), m.a = kGcnScratchDescDw * 4u;
        g.put(m);
        g.wait_lgkm();
        out_meta.uses_scratch = true;
    }
    bool sbufs = false;
    for (const S::Inst& in : ir.code) sbufs |= in.op == S::Op::kLdG || in.op == S::Op::kStG || in.op == S::Op::kAtomG;
    if (!g.cs && sbufs) { // graphics stages: the storage buffer table at the address in the texture table
        const Opd t = g.smrd(kSmLoad2, R(g.r_tab), kGcnGfxSbufPtrDw * 4u, 2);
        g.r_sbuf = t.v;
        g.regs[g.r_sbuf].flags |= kRegWhole;
        g.wait_lgkm();
    }
    if (!g.cs && !ir.images.empty()) { // graphics stages: the image table at the address in the texture table
        if (ir.images.size() > kGcnMaxImages) return false;
        out_meta.img_count = static_cast<uint32_t>(ir.images.size());
        for (uint32_t i = 0; i < out_meta.img_count; ++i) out_meta.img_units[i] = ir.images[i].unit;
        const Opd t = g.smrd(kSmLoad2, R(g.r_tab), kGcnGfxImgPtrDw * 4u, 2);
        g.r_img = t.v;
        g.regs[g.r_img].flags |= kRegWhole;
        g.wait_lgkm();
    }

    if (g.vs) {
        g.r_vtab = g.fixed(Rc::kS, 0, 2);
        g.r_base_inst = g.fixed(Rc::kS, 6);
        const uint32_t vid = g.fixed(Rc::kV, 0);
        uint32_t iid = kNone;
        g.sop1(kSMovB64, R(g.r_live), H(kExec));
        g.sop1(kSMovB64, R(g.r_run), H(kExec));
        if (ls) { // RelAutoIndex: the vertex's place among the input vertices of the HS workgroup
            g.r_rp = g.vreg(Rc::kV, 1, 1, kRegSpill);
            g.copy(R(g.r_rp), R(g.fixed(Rc::kV, 1)));
        }
        if (vs_primid) { // VSPrimID in v2 (VGT_PRIMITIVEID_EN), exported for the FS
            g.r_vsprim = g.vreg(Rc::kV);
            g.copy(R(g.r_vsprim), R(g.fixed(Rc::kV, 2)));
        }
        // copy shader: input i (GS output i) component c at GSVS dword (i * 4 + c) * max * 16 + VGPR0 (radeonsi);
        // VGPR0 includes the region of the wave's vertex stream (streamout config bits 24-25 with stream output)
        Opd ring, vo;
        if (copy) {
            out_meta.gs_max_vert = opts.gs_copy_max, out_meta.gsvs_comps = static_cast<uint16_t>(n_in * 4u);
            out_meta.gs_streams = opts.gs_copy_streams;
            ring = g.smrd(kSmLoad4, R(g.r_vtab), kGcnVtxRingOff, 4);
            vo = g.tv();
            g.valu(VOp::kLshlrev, vo, H(128u + 2u), R(vid));
            if (so && opts.gs_copy_streams > 1u) {
                g.r_sid = g.vreg(Rc::kV);
                g.valu(VOp::kBfeU, R(g.r_sid), R(g.fixed(Rc::kS, ub)), H(128u + 24u), H(128u + 2u));
            }
            g.wait_lgkm();
        }
        for (uint32_t i = 0; i < n_in; ++i) {
            const S::Io& in = ir.inputs[i];
            if (copy) {
                for (uint8_t c = 0; c < 4; ++c) {
                    const uint32_t base = (i * 4u + c) * opts.gs_copy_max * 64u;
                    Opd a = vo;
                    if (base >= 4096u) a = g.tv(), g.valu(VOp::kAddI, a, L(base), vo);
                    g.mubuf(kBufLoad1, R(g.io_reg(g.in_vr, i, c)), a, ring, H(kInl0), base >= 4096u ? 0u : base,
                            static_cast<uint16_t>(kFOffen | kFGlc | kFSlc));
                }
                g.wait_vm();
                continue;
            }
            if (in.sem == S::Sem::kVertexId || in.sem == S::Sem::kInstanceId) {
                if (in.sem == S::Sem::kVertexId) {
                    g.copy(R(g.io_reg(g.in_vr, i, 0)), R(vid));
                } else {
                    // VGPR_COMP_CNT = 3: INSTANCE_ID in v3 (LS: 2, in v2), plus base_instance
                    out_meta.uses_instance_id = true;
                    if (iid == kNone) iid = g.fixed(Rc::kV, ls ? 2u : 3u);
                    hw_vgprs = ls ? 3u : 4u;
                    g.valu(VOp::kAddI, R(g.io_reg(g.in_vr, i, 0)), R(g.r_base_inst), R(iid));
                }
                for (uint8_t c = 1; c < 4; ++c) g.copy(R(g.io_reg(g.in_vr, i, c)), H(kInl0));
                continue;
            }
            if (in.sem != S::Sem::kGeneric || in.index >= 16u) return false;
            out_meta.attrib_mask |= 1u << in.index;
            const Opd vb = g.smrd(kSmLoad4, R(g.r_vtab), in.index * 16u, 4);
            // instance divisor {enabled, m, s1, s2} after the V#s: base_instance + INSTANCE_ID / divisor as
            // (t + ((n - t) >> s1)) >> s2 with t = mulhi(m, n) (Granlund-Montgomery), else VERTEX_ID
            const Opd dv = g.smrd(kSmLoad4, R(g.r_vtab), kGcnVtxDivOff + in.index * 16u, 4);
            g.wait_lgkm();
            out_meta.uses_instance_id = true;
            if (iid == kNone) iid = g.fixed(Rc::kV, ls ? 2u : 3u);
            hw_vgprs = ls ? 3u : 4u;
            const Opd t = g.tv(), u = g.tv(), u1 = g.tv(), u2 = g.tv(), q = g.tv(), ii = g.tv(), idx = g.tv();
            const Opd on = R(g.vreg(Rc::kS, 2, 2));
            g.valu(VOp::kMulHiU, t, R(dv.v, 1), R(iid));
            g.valu(VOp::kSubI, u, R(iid), t);
            g.valu(VOp::kLshrrev, u1, R(dv.v, 2), u);
            g.valu(VOp::kAddI, u2, u1, t);
            g.valu(VOp::kLshrrev, q, R(dv.v, 3), u2);
            g.valu(VOp::kAddI, ii, R(g.r_base_inst), q);
            g.valu(VOp::kCmpGtU, on, R(dv.v, 0), g.vgpr(H(kInl0)));
            g.valu(VOp::kCndmask, idx, R(vid), ii, on);
            const Opd v = R(g.vreg(Rc::kV, 4, 1));
            g.mubuf(kBufLoadFmt4, v, idx, vb, H(kInl0), 0, kFIdxen); // BUFFER_LOAD_FORMAT_XYZW by vertex index
            g.wait_vm();
            for (uint8_t c = 0; c < 4; ++c) g.copy(R(g.io_reg(g.in_vr, i, c)), R(v.v, c));
        }
        if (vs_primid && hw_vgprs < 3u) hw_vgprs = 3u;
        if (edge) { // byte of the vertex as R8 UINT, 0 or 1 (radeonsi's umin with 1)
            const Opd eb = g.smrd(kSmLoad4, R(g.r_vtab), kGcnVtxEdgeOff, 4), ev = g.tv();
            g.wait_lgkm();
            g.mubuf(kBufLoadFmt1, ev, R(vid), eb, H(kInl0), 0, kFIdxen);
            g.wait_vm();
            r_edge = g.vreg(Rc::kV);
            g.valu(VOp::kMinU, R(r_edge), H(128u + 1u), ev);
        }
        if (ls && hw_vgprs < 2u) hw_vgprs = 2u; // RelAutoIndex in v1
    } else if (g.tcs) {
        if (!tcs_prologue(g, out_meta, opts)) return false;
    } else if (g.tes) {
        if (!tes_prologue(g, out_meta, vs_primid, hw_vgprs)) return false;
    } else if (g.gs) {
        // v0, v1 vertex offsets 0, 1, v2 primitive id, v3..v6 offsets 2..5, v7 invocation id (SI-VI)
        g.r_vtab = g.fixed(Rc::kS, 0, 2);
        g.r_gs2vs = g.fixed(Rc::kS, kGcnGsUserSgprs), g.r_wave = g.fixed(Rc::kS, kGcnGsUserSgprs + 1u);
        g.regs[g.r_gs2vs].flags = kRegWhole, g.regs[g.r_wave].flags = kRegWhole;
        // the GS table: the ESGS V#, then the GSVS V# of each vertex stream
        const uint32_t streams = S::vertex_streams(ir);
        if (streams > S::kMaxVertexStreams) return false;
        g.r_esgs = g.vreg(Rc::kS, 4, 4, kRegWhole);
        for (uint32_t k = 0; k <= streams; ++k) {
            const uint32_t r = k ? (g.r_gsvs[k - 1u] = g.vreg(Rc::kS, 4, 4, kRegWhole)) : g.r_esgs;
            MInst m;
            m.k = Mk::kSmrd, m.op = kSmLoad4, m.d = R(r), m.s[0] = R(g.r_vtab), m.a = k * 16u;
            g.put(m);
        }
        g.wait_lgkm();
        g.sop1(kSMovB64, R(g.r_live), H(kExec));
        g.sop1(kSMovB64, R(g.r_run), H(kExec));
        for (uint32_t k = 0; k < streams; ++k) {
            g.r_cnt[k] = g.vreg(Rc::kV);
            g.copy(R(g.r_cnt[k]), H(kInl0));
        }
        out_meta.gs_streams = static_cast<uint8_t>(streams);
        if (!g.gs_slot.resize(n_in)) return false;
        uint32_t slots = 0;
        for (uint32_t i = 0; i < n_in; ++i) {
            const S::Io& in = ir.inputs[i];
            g.gs_slot[i] = -1;
            if (!S::prim_input(in.sem)) {
                g.gs_slot[i] = static_cast<int32_t>(slots++);
                continue;
            }
            g.copy(R(g.io_reg(g.in_vr, i, 0)), R(g.fixed(Rc::kV, in.sem == S::Sem::kPrimitiveId ? 2u : 7u)));
            for (uint8_t c = 1; c < 4; ++c) g.copy(R(g.io_reg(g.in_vr, i, c)), H(kInl0));
        }
        if (slots > 255u || ir.gs_max_vertices == 0u) return false;
        out_meta.esgs_slots = static_cast<uint16_t>(slots), out_meta.gs_max_vert = ir.gs_max_vertices;
        out_meta.gsvs_comps = static_cast<uint16_t>(n_out * 4u);
    } else if (g.cs) {
        if (!cs_prologue(g, out_meta, hw_vgprs)) return false;
    } else {
        g.r_prim = g.fixed(Rc::kS, 6);
        const bool per_sample = opts.raster & kGcnFsPerSample;
        const uint8_t stip = opts.raster & kGcnFsStipple;
        auto varying = [](S::Sem v) {
            return v == S::Sem::kGeneric || v == S::Sem::kColor || v == S::Sem::kTexCoord || v == S::Sem::kFog ||
                   v == S::Sem::kPointCoord || v == S::Sem::kPrimitiveId || v == S::Sem::kLayer ||
                   v == S::Sem::kClipDist || v == S::Sem::kCullDist;
        };
        // primitive id and layer: integer parameters of the GS copy shader, flat; point coordinates interpolate
        auto flat_in = [](const S::Io& in) {
            return in.sem == S::Sem::kPrimitiveId || in.sem == S::Sem::kLayer ||
                   (in.interp == S::Interp::kFlat && in.sem != S::Sem::kPointCoord);
        };
        // SPI_PS_INPUT_ENA (= ADDR): barycentrics at bit linear * 4 + location (sample 0, center 1, centroid 2),
        // POS_X..W_FLOAT, FRONT_FACE, ANCILLARY (sample id), SAMPLE_COVERAGE; their VGPRs follow in bit order
        auto bary = [](const S::Io& in, uint32_t loc) { return 1u << ((in.interp == S::Interp::kNoPerspective ? 4u : 0u) + loc); };
        auto loc_of = [&](const S::Io& in) -> uint32_t { return in.sample || per_sample ? 0u : in.centroid ? 2u : 1u; };
        uint32_t ena = 0;
        for (uint32_t i = 0; i < n_in; ++i) {
            const S::Io& in = ir.inputs[i];
            if (varying(in.sem) && !flat_in(in)) ena |= bary(in, loc_of(in));
            if (in.sem == S::Sem::kFragCoord || in.sem == S::Sem::kSamplePos) ena |= 0xFu << 8;
            if (in.sem == S::Sem::kFrontFace || (in.sem == S::Sem::kColor && (opts.raster & kGcnFsTwoSide))) ena |= 1u << 12;
            if (in.sem == S::Sem::kSampleId) ena |= 1u << 13;
            if (in.sem == S::Sem::kSampleMask) ena |= 1u << 14 | (per_sample ? 1u << 13 : 0u);
        }
        bool interp_ops = false, interp_off = false;
        for (const S::Inst& x : ir.code) {
            if (!S::is_interp(x.op) || x.src[0].index >= n_in) continue;
            const S::Io& in = ir.inputs[x.src[0].index];
            interp_ops = true;
            if (flat_in(in) || (x.op == S::Op::kInterpS && opts.samples <= 1u)) continue;
            interp_off |= x.op != S::Op::kInterpC;
            ena |= bary(in, x.op == S::Op::kInterpC ? 2u : 1u);
        }
        for (const S::Inst& x : ir.code)
            out_meta.interp_sample |= x.op == S::Op::kInterpS && x.src[0].index < n_in && !flat_in(ir.inputs[x.src[0].index]);
        if (stip) ena |= 0xFu << 8, out_meta.uses_kill = true;
        if (stip && stip != kGcnFsStipple) ena |= 1u << 12;
        if (!(ena & 0x77u)) ena |= 1u << 1; // one barycentric pair at least (radeonsi)
        if ((ena >> 11 & 1u) && !(ena & 0xFu)) ena |= 1u << 1; // POS_W_FLOAT needs a perspective pair (radeonsi)
        out_meta.ps_input_ena = static_cast<uint16_t>(ena);
        out_meta.uses_frag_coord = ena >> 8 & 1u;
        out_meta.uses_front_face = ena >> 12 & 1u;
        static constexpr uint8_t kInVgprs[16] = {2, 2, 2, 3, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1};
        auto at = [&](uint32_t bit) {
            uint32_t n = 0;
            for (uint32_t k = 0; k < bit; ++k) n += (ena >> k & 1u) ? kInVgprs[k] : 0u;
            return n;
        };
        hw_vgprs = at(16);
        const uint32_t pos = at(8), ff = at(12), anc = at(13), cov = at(14);
        // r_live the pixels the wave started with: the exports run without the helper lanes (LLVM and ACO)
        g.sop1(kSMovB32, H(kM0), R(g.r_prim));
        g.sop1(kSMovB64, R(g.r_live), H(kExec));
        g.sop1(kSWqmB64, H(kExec), H(kExec));
        g.sop1(kSMovB64, R(g.r_run), H(kExec));
        for (uint32_t b = 0; b < 7; ++b)
            for (uint32_t k = 0; k < 2; ++k) {
                uint32_t& r = g.ij[b >> 2][b & 3u][k];
                r = kNone;
                if (b == 3 || !(ena >> b & 1u)) continue;
                r = g.vreg(Rc::kV);
                g.copy(R(r), R(g.fixed(Rc::kV, at(b) + k)));
            }
        if (interp_off) g.r_yscale = g.vreg(Rc::kS), g.copy(R(g.r_yscale), R(g.fixed(Rc::kS, 5)));
        if (interp_ops && (opts.raster & kGcnFsTwoSide)) g.r_face = g.vreg(Rc::kV), g.copy(R(g.r_face), R(g.fixed(Rc::kV, ff)));
        auto ij_of = [&](const S::Io& in, uint32_t k) {
            return R(g.ij[in.interp == S::Interp::kNoPerspective ? 1 : 0][loc_of(in)][k]);
        };
        uint32_t param = 0;
        // stipple: bit x % 32 of the row at (y % 32) * 4 in the stipple V#; the pixel stays a helper lane (only
        // r_live drops it) so derivatives of its quad hold
        if (stip) {
            const Opd xi = g.tv(), yi = g.tv(), off = g.tv(), off4 = g.tv(), row = g.tv(), bit = g.tv(), b1 = g.tv();
            const Opd desc = g.smrd(kSmLoad4, R(g.r_tab), kGcnStippleDescDw * 4u, 4);
            g.valu(VOp::kCvtU32F32, xi, R(g.fixed(Rc::kV, pos)));
            g.valu(VOp::kCvtU32F32, yi, R(g.fixed(Rc::kV, pos + 1u)));
            g.valu(VOp::kAnd, off, H(128u + 31u), yi);
            g.valu(VOp::kLshlrev, off4, H(128u + 2u), off);
            g.wait_lgkm();
            g.mubuf(kBufLoad1, row, off4, desc, H(kInl0), 0, kFOffen);
            g.wait_vm();
            g.valu(VOp::kLshrrev, bit, xi, row);
            g.valu(VOp::kAnd, b1, H(128u + 1u), bit);
            const Opd gap = R(g.vreg(Rc::kS, 2, 2));
            g.valu(VOp::kCmpEqU, gap, H(kInl0), b1);
            if (stip != kGcnFsStipple) { // one face fills: front where FRONT_FACE is positive
                const Opd face = R(g.vreg(Rc::kS, 2, 2));
                g.valu(VOp::kCmpLtF, face, H(kInl0), R(g.fixed(Rc::kV, ff)));
                g.sop2(stip == kGcnFsStippleFront ? kSAndB64 : kSAndn2B64, gap, gap, face);
            }
            g.has_kill_or_ret = true;
            g.sop2(kSAndn2B64, R(g.r_live), R(g.r_live), gap);
        }
        if (!g.in_param.resize(n_in)) return false;
        for (uint32_t i = 0; i < n_in; ++i) {
            const S::Io& in = ir.inputs[i];
            g.in_param[i] = -1;
            auto zero = [&](uint8_t from) {
                for (uint8_t c = from; c < 4; ++c) g.copy(R(g.io_reg(g.in_vr, i, c)), H(kInl0));
            };
            if (in.sem == S::Sem::kFragCoord || in.sem == S::Sem::kSamplePos) {
                // y = POS_Y * s5 + s4 (pipe::coord_rows), w = 1 / POS_W; the sample position: their fractions (POS
                // at the sample with POS_FLOAT_LOCATION)
                const bool sp = in.sem == S::Sem::kSamplePos;
                const Opd ty = g.tv(), y = sp ? g.tv() : R(g.io_reg(g.in_vr, i, 1));
                g.valu(VOp::kMulF, ty, R(g.fixed(Rc::kS, 5)), R(g.fixed(Rc::kV, pos + 1u)));
                g.valu(VOp::kAddF, y, R(g.fixed(Rc::kS, 4)), ty);
                if (sp) {
                    g.valu(VOp::kFract, R(g.io_reg(g.in_vr, i, 0)), R(g.fixed(Rc::kV, pos)));
                    g.valu(VOp::kFract, R(g.io_reg(g.in_vr, i, 1)), y);
                    zero(2);
                    continue;
                }
                g.copy(R(g.io_reg(g.in_vr, i, 0)), R(g.fixed(Rc::kV, pos)));
                g.copy(R(g.io_reg(g.in_vr, i, 2)), R(g.fixed(Rc::kV, pos + 2u)));
                g.valu(VOp::kRcp, R(g.io_reg(g.in_vr, i, 3)), R(g.fixed(Rc::kV, pos + 3u)));
                continue;
            }
            if (in.sem == S::Sem::kHelper) { // the lanes s_wqm added, and those the stipple leaves out
                g.valu(VOp::kCndmask, R(g.io_reg(g.in_vr, i, 0)), H(193u), H(kInl0), R(g.r_live));
                zero(1);
                continue;
            }
            if (in.sem == S::Sem::kFrontFace) {
                g.valu(VOp::kCmpLtF, H(kVcc), H(kInl0), R(g.fixed(Rc::kV, ff)));
                g.valu(VOp::kCndmask, R(g.io_reg(g.in_vr, i, 0)), H(kInl0), H(193u), H(kVcc));
                zero(1);
                continue;
            }
            // ANCILLARY bits 8..11: the sample; the coverage of the pixel, of its sample when shading per sample
            if (in.sem == S::Sem::kSampleId || (in.sem == S::Sem::kSampleMask && per_sample)) {
                const Opd sid = in.sem == S::Sem::kSampleId ? R(g.io_reg(g.in_vr, i, 0)) : g.tv();
                g.valu(VOp::kBfeU, sid, R(g.fixed(Rc::kV, anc)), H(128u + 8u), H(128u + 4u));
                if (in.sem == S::Sem::kSampleMask) {
                    const Opd bit = g.tv();
                    g.valu(VOp::kLshlrev, bit, sid, H(128u + 1u));
                    g.valu(VOp::kAnd, R(g.io_reg(g.in_vr, i, 0)), bit, R(g.fixed(Rc::kV, cov)));
                }
                zero(1);
                continue;
            }
            if (in.sem == S::Sem::kSampleMask) {
                g.copy(R(g.io_reg(g.in_vr, i, 0)), R(g.fixed(Rc::kV, cov)));
                zero(1);
                continue;
            }
            // point coordinates: a parameter the SPI fills with the sprite's (s, t, 0, 1) (PT_SPRITE_TEX)
            if (varying(in.sem)) {
                if (param >= GcnPipeShader::kMaxParams) return false;
                const bool ints = in.sem == S::Sem::kPrimitiveId || in.sem == S::Sem::kLayer;
                const S::Interp interp = ints ? S::Interp::kFlat : in.interp;
                const bool flat = flat_in(in);
                out_meta.varyings[param] = {in.sem, in.index, interp};
                g.in_param[i] = static_cast<int32_t>(param);
                for (uint8_t c = 0; c < 4; ++c)
                    g.intrp(R(g.io_reg(g.in_vr, i, c)), param, c, flat ? Opd{} : ij_of(in, 0), flat ? Opd{} : ij_of(in, 1));
                ++param;
                // two-sided: the back colour in the next parameter replaces the front one on back faces
                if (in.sem == S::Sem::kColor && (opts.raster & kGcnFsTwoSide)) {
                    if (param >= GcnPipeShader::kMaxParams) return false;
                    out_meta.varyings[param] = {S::Sem::kBackColor, in.index, in.interp};
                    const Opd face = R(g.vreg(Rc::kS, 2, 2));
                    g.valu(VOp::kCmpLtF, face, H(kInl0), R(g.fixed(Rc::kV, ff)));
                    for (uint8_t c = 0; c < 4; ++c) {
                        const Opd b = g.tv();
                        g.intrp(b, param, c, flat ? Opd{} : ij_of(in, 0), flat ? Opd{} : ij_of(in, 1));
                        const Opd f = R(g.io_reg(g.in_vr, i, c));
                        g.valu(VOp::kCndmask, f, b, f, face);
                    }
                    ++param;
                }
                continue;
            }
            return false; // unsupported FS input semantic
        }
        out_meta.num_params = param;
    }
    g.prologue_end = static_cast<uint32_t>(g.code.size());

    const size_t n_inst = ir.code.size();
    for (size_t i = 0; i < n_inst; ++i) {
        const S::Inst& ins = ir.code[i];
        if (ins.op == S::Op::kRet && i + 1u == n_inst) break;
        if (!g.emit_inst(ins) || !g.ok) return false;
    }
    if (!g.ifs.empty() || !g.loops.empty()) return false;
    const uint32_t last = g.cur_blk();
    const uint32_t endb = g.new_block();
    g.edge(last, endb);
    for (uint32_t b : g.rets) g.edge(b, endb);
    if (g.has_kill_or_ret || g.fs || g.tcs) g.sop1(kSMovB64, H(kExec), R(g.r_live));
    if (g.fs && out_meta.uses_kill) { // all lanes killed: the NULL export with DONE and EXEC 0, as LLVM and ACO
        const uint32_t live = g.new_label();
        g.branch(kPExecnz, live);
        const Opd v[4] = {};
        g.exp(9u, v, 0x0, kFVm | kFDone);
        g.sopp(kPEnd);
        g.place_label(live);
    }

    // Exports. ES: the outputs the GS reads to their ESGS slots, k * 16 + c * 4 in a V# swizzled across the lanes
    // at the es2gs offset (radeonsi gfx6 layout); GS: GS_DONE
    if (ls) { // LS: the outputs the HS reads to their LDS slots at RelAutoIndex * stride (radeonsi)
        if (opts.ls_slots > 255u) return false;
        const uint32_t stride = opts.ls_slots ? opts.ls_slots * 16u + 4u : 0u;
        out_meta.lds_in_stride = static_cast<uint16_t>(stride);
        g.sop1(kSMovB32, H(kM0), H(inline_int(-1)));
        const Opd a = g.tv();
        g.valu(VOp::kMulLoU, a, L(stride), R(g.r_rp));
        for (uint32_t k = 0; k < opts.ls_slots; ++k)
            for (uint32_t i = 0; i < n_out; ++i) {
                if (ir.outputs[i].sem != opts.ls[k].sem || ir.outputs[i].index != opts.ls[k].index) continue;
                for (uint8_t c = 0; c < 4; ++c) g.ds(kDsWrite, {}, a, R(g.io_reg(g.out_vr, i, c)), k * 16u + c * 4u);
            }
    } else if (es) {
        out_meta.esgs_slots = static_cast<uint16_t>(opts.es_slots);
        const Opd ring = g.smrd(kSmLoad4, R(g.r_vtab), kGcnVtxRingOff, 4);
        g.wait_lgkm();
        if (opts.es_slots > 255u) return false;
        for (uint32_t k = 0; k < opts.es_slots; ++k)
            for (uint32_t i = 0; i < n_out; ++i) {
                if (ir.outputs[i].sem != opts.es[k].sem || ir.outputs[i].index != opts.es[k].index) continue;
                for (uint8_t c = 0; c < 4; ++c)
                    g.mubuf(kBufStore1, R(g.io_reg(g.out_vr, i, c)), {}, ring, R(g.fixed(Rc::kS, es2gs_sgpr)),
                            k * 16u + c * 4u, static_cast<uint16_t>(kFStore | kFGlc | kFSlc));
            }
    } else if (g.gs) {
        g.sopp(kPWait, 0x0F70u);
        g.gs_msg(kMsgGsDone);
    } else if (g.tcs) {
        if (!tcs_epilogue(g, opts)) return false;
    } else if (vtx) {
        int32_t pos_idx = -1, psize_idx = -1, layer_idx = -1, clip_idx[2] = {-1, -1}, cull_idx[2] = {-1, -1};
        uint32_t params = 0;
        auto outv = [&](uint32_t o, uint8_t c) { return R(g.io_reg(g.out_vr, o, c)); };
        // Stream output (radeonsi's legacy streamout): lanes below the VGT's vertex count store their captured
        // components at (write index + lane) * stride + buffer offset * 4
        if (so) {
            out_meta.so_nbuf = static_cast<uint8_t>(so->nbuf);
            const Opd lane = g.tv(), lo = g.tv(), cnt = g.tv(), idx = g.tv();
            const uint32_t cfg = g.fixed(Rc::kS, ub), widx = g.fixed(Rc::kS, ub + 1u);
            g.valu(VOp::kMbcntLo, lo, H(193u), H(kInl0));
            g.valu(VOp::kMbcntHi, lane, H(193u), lo);
            g.valu(VOp::kBfeU, cnt, R(cfg), H(128u + 16u), H(128u + 7u));
            g.valu(VOp::kAddI, idx, R(widx), lane);
            const Opd in = R(g.vreg(Rc::kS, 2, 2));
            g.valu(VOp::kCmpGtU, in, cnt, lane);
            Opd off[abi::kPipeMaxStreamBuffers], vb[abi::kPipeMaxStreamBuffers];
            for (uint32_t b = 0; b < so->nbuf; ++b) { // lanes past the count store out of range (buffers < 2 GiB)
                const Opd t = g.tv(), u = g.tv(), sb = g.ts();
                off[b] = g.tv();
                g.valu(VOp::kMulLoU, t, L(so->buf[b].stride), idx);
                g.sop2(kSLshlB32, sb, R(g.fixed(Rc::kS, ub + 2u + b)), H(128u + 2u));
                g.valu(VOp::kAddI, u, sb, t);
                Opd inb = in;
                if (g.r_sid != kNone) { // buffers of other streams than the wave's store nothing
                    const Opd m = R(g.vreg(Rc::kS, 2, 2));
                    inb = R(g.vreg(Rc::kS, 2, 2));
                    g.valu(VOp::kCmpEqU, m, L(so->buf[b].stream), R(g.r_sid));
                    g.sop2(kSAndB64, inb, in, m);
                }
                g.valu(VOp::kCndmask, off[b], L(0x80000000u), u, inb);
                vb[b] = g.smrd(kSmLoad4, R(g.r_vtab), kGcnVtxSoOff + b * 16u, 4);
            }
            g.wait_lgkm();
            for (uint32_t k = 0; k < so->ndecl; ++k) {
                const gpu::pipe::StreamDecl& sd = so->decl[k];
                uint32_t o = n_out;
                for (uint32_t i = 0; i < n_out; ++i)
                    if (ir.outputs[i].sem == sd.sem && ir.outputs[i].index == sd.index) o = i;
                if (o == n_out || sd.buffer >= so->nbuf || sd.first + sd.count > 4u || sd.offset + sd.count * 4u > 4096u)
                    return false;
                for (uint8_t c = 0; c < sd.count; ++c)
                    g.mubuf(kBufStore1, outv(o, static_cast<uint8_t>(sd.first + c)), off[sd.buffer], vb[sd.buffer], H(kInl0),
                            sd.offset + c * 4u, static_cast<uint16_t>(kFStore | kFOffen | kFGlc));
            }
            if (g.r_sid != kNone) { // vertices of streams above 0 are not rasterized: their waves end without exports
                const Opd save = R(g.vreg(Rc::kS, 2, 2)), m = R(g.vreg(Rc::kS, 2, 2));
                const uint32_t rast = g.new_label();
                g.valu(VOp::kCmpEqU, m, H(kInl0), R(g.r_sid));
                g.sop1(kSMovB64, save, H(kExec));
                g.sop2(kSAndB64, H(kExec), H(kExec), m);
                g.branch(kPExecnz, rast);
                g.sopp(kPWait, 0x0F70u);
                g.sopp(kPEnd);
                g.place_label(rast);
                g.sop1(kSMovB64, H(kExec), save);
            }
        }
        for (uint32_t i = 0; i < n_out; ++i) {
            const S::Io& o = ir.outputs[i];
            if (o.sem == S::Sem::kPosition) {
                pos_idx = static_cast<int32_t>(i);
            } else if (o.sem == S::Sem::kPointSize) {
                psize_idx = static_cast<int32_t>(i);
                out_meta.writes_point_size = true;
            } else if (o.sem == S::Sem::kClipDist && o.index < 2u) {
                clip_idx[o.index] = static_cast<int32_t>(i);
                out_meta.clip_dist_mask |= static_cast<uint8_t>(0xFu << (o.index * 4u));
            } else if (o.sem == S::Sem::kCullDist && o.index < 2u) {
                cull_idx[o.index] = static_cast<int32_t>(i);
            }
            if (o.sem == S::Sem::kGeneric || o.sem == S::Sem::kColor || o.sem == S::Sem::kTexCoord ||
                o.sem == S::Sem::kFog || o.sem == S::Sem::kBackColor || o.sem == S::Sem::kPrimitiveId ||
                o.sem == S::Sem::kLayer) {
                if (o.sem == S::Sem::kLayer) layer_idx = static_cast<int32_t>(i), out_meta.writes_layer = true;
                if (params >= GcnPipeShader::kMaxParams) return false;
                out_meta.varyings[params] = {o.sem, o.index, o.interp};
                const Opd v[4] = {outv(i, 0), outv(i, 1), outv(i, 2), outv(i, 3)};
                g.exp(static_cast<uint8_t>(32u + params), v, 0xF, 0);
                ++params;
            }
        }
        if (vs_primid) {
            if (params >= GcnPipeShader::kMaxParams) return false;
            out_meta.varyings[params] = {S::Sem::kPrimitiveId, 0, S::Interp::kFlat};
            const Opd v[4] = {R(g.r_vsprim), {}, {}, {}};
            g.exp(static_cast<uint8_t>(32u + params++), v, 0x1, 0); // .x, an integer
        }
        // distances also as parameters for fragment shaders that read them, while parameters are left
        for (uint32_t i = 0; i < n_out && params < GcnPipeShader::kMaxParams; ++i) {
            const S::Io& o = ir.outputs[i];
            if (o.sem != S::Sem::kClipDist && o.sem != S::Sem::kCullDist) continue;
            out_meta.varyings[params] = {o.sem, o.index, o.interp};
            const Opd v[4] = {outv(i, 0), outv(i, 1), outv(i, 2), outv(i, 3)};
            g.exp(static_cast<uint8_t>(32u + params++), v, 0xF, 0);
        }
        out_meta.num_params = params;
        // position vectors after POS0 come packed in the order the PA takes them: misc (point size x, layer z),
        // then clip distances 0..3 and 4..7 (radeonsi's VS_OUT_MISC_VEC_ENA, VS_OUT_CCDIST0/1_VEC_ENA)
        uint8_t pos_n = 1;
        if (psize_idx >= 0 || layer_idx >= 0 || r_edge != kNone) { // edge flag y, an integer
            const Opd v[4] = {psize_idx >= 0 ? outv(static_cast<uint32_t>(psize_idx), 0) : Opd{},
                              r_edge != kNone ? R(r_edge) : Opd{},
                              layer_idx >= 0 ? outv(static_cast<uint32_t>(layer_idx), 0) : Opd{}, {}};
            g.exp(static_cast<uint8_t>(12u + pos_n++), v,
                  (psize_idx >= 0 ? 0x1u : 0u) | (r_edge != kNone ? 0x2u : 0u) | (layer_idx >= 0 ? 0x4u : 0u), 0);
        }
        // the 8 distances of the PA: clip distance k in slot k, cull distances packed behind the written clip
        // components (radeonsi's culldist_mask << num_clipdist)
        Opd dist[8] = {};
        for (uint32_t c = 0; c < 2; ++c)
            if (clip_idx[c] >= 0)
                for (uint8_t k = 0; k < 4; ++k) dist[c * 4u + k] = outv(static_cast<uint32_t>(clip_idx[c]), k);
        if (cull_idx[0] >= 0 || cull_idx[1] >= 0) {
            uint32_t clip_n = 0;
            for (uint32_t c = 0; c < 2; ++c)
                if (clip_idx[c] >= 0) {
                    const uint8_t m = ir.outputs[static_cast<uint32_t>(clip_idx[c])].mask & 0xFu;
                    if (m) clip_n = c * 4u + (32u - static_cast<uint32_t>(__builtin_clz(m)));
                }
            out_meta.clip_dist_mask &= static_cast<uint8_t>((1u << clip_n) - 1u);
            for (uint32_t c = 0; c < 2; ++c)
                for (uint8_t k = 0; cull_idx[c] >= 0 && k < 4; ++k) {
                    if (!(ir.outputs[static_cast<uint32_t>(cull_idx[c])].mask >> k & 1u)) continue;
                    const uint32_t slot = clip_n + c * 4u + k;
                    if (slot >= 8u) return false;
                    dist[slot] = outv(static_cast<uint32_t>(cull_idx[c]), k);
                    out_meta.cull_dist_mask |= static_cast<uint8_t>(1u << slot);
                }
        }
        for (uint32_t c = 0; c < 2; ++c) {
            const uint32_t m = ((out_meta.clip_dist_mask | out_meta.cull_dist_mask) >> (c * 4u)) & 0xFu;
            if (!m) continue;
            const Opd v[4] = {dist[c * 4u], dist[c * 4u + 1u], dist[c * 4u + 2u], dist[c * 4u + 3u]};
            g.exp(static_cast<uint8_t>(12u + pos_n++), v, static_cast<uint8_t>(m), 0);
        }
        out_meta.pos_exports = pos_n;
        if (pos_idx >= 0) {
            const uint32_t o = static_cast<uint32_t>(pos_idx);
            const Opd v[4] = {outv(o, 0), outv(o, 1), outv(o, 2), outv(o, 3)};
            g.exp(12u, v, 0xF, kFDone); // POS0
        } else { // no position written (vertex shaders before a geometry shader that makes its own): (0, 0, 0, 1)
            const Opd z = g.vgpr(H(kInl0)), one = g.vgpr(L(0x3F800000u));
            const Opd v[4] = {z, z, z, one};
            g.exp(12u, v, 0xF, kFDone);
        }
    } else if (!g.cs) {
        Vec<uint32_t> mrt;
        int32_t depth_idx = -1, color1 = -1, mask_idx = -1;
        for (uint32_t i = 0; i < n_out; ++i) {
            const S::Io& o = ir.outputs[i];
            if (o.sem == S::Sem::kColor1) {
                color1 = static_cast<int32_t>(i);
                out_meta.writes_color1 = true;
            } else if (opts.dual_src && o.sem == S::Sem::kColor && o.index > 0u) {
                continue; // dual-source blending draws target 0 only
            } else if (o.sem == S::Sem::kColor && o.index < 8u) {
                out_meta.mrt_mask |= static_cast<uint8_t>(1u << o.index);
                mrt.push(i);
            } else if (o.sem == S::Sem::kDepth) {
                depth_idx = static_cast<int32_t>(i);
                out_meta.writes_depth = true;
            } else if (o.sem == S::Sem::kSampleMask) {
                mask_idx = static_cast<int32_t>(i);
                out_meta.writes_mask = true;
            }
        }
        // MRT exports in the SPI_SHADER_COL_FORMAT of their target (ZERO: none)
        struct Mrt {
            uint8_t target;
            uint32_t o, fmt;
        };
        Vec<Mrt> exps;
        auto add = [&](uint8_t target, uint32_t o) {
            const uint32_t f = opts.col_fmt == kGcnColFmtAuto ? (opts.exp_f32 ? kGcnSpi32Abgr : kGcnSpiFp16Abgr)
                                                              : (opts.col_fmt >> (target * 4u)) & 0xFu;
            if (f != kGcnSpiZero && !exps.push({target, o, f})) g.ok = false;
        };
        if (!mrt.empty() && out_meta.color0_all && opts.rt_count > 1u) {
            for (uint8_t rt = 0; rt < opts.rt_count; ++rt) add(rt, mrt[0]);
        } else {
            for (uint32_t k = 0; k < mrt.size(); ++k) add(ir.outputs[mrt[k]].index, mrt[k]);
        }
        // one colour unwritten: the other stands in for it (gpu::sw blends colour 0 as the second one)
        int32_t color0 = -1;
        for (uint32_t k = 0; k < mrt.size() && color0 < 0; ++k)
            if (ir.outputs[mrt[k]].index == 0u) color0 = static_cast<int32_t>(mrt[k]);
        if (opts.dual_src && color0 < 0 && color1 >= 0) out_meta.mrt_mask |= 1u, add(0u, static_cast<uint32_t>(color1));
        if (opts.dual_src && color1 < 0) color1 = color0;
        if (opts.dual_src && color1 >= 0) out_meta.mrt_mask |= 2u, add(1u, static_cast<uint32_t>(color1));
        auto emit_mrt = [&](const Mrt& e, bool done) {
            Opd v[4];
            for (uint8_t c = 0; c < 4; ++c) v[c] = R(g.io_reg(g.out_vr, e.o, c));
            if (opts.clamp_mask >> e.target & 1u) // to [0, 1] (NaN to 0, as v_max_f32 picks the number)
                for (uint8_t c = 0; c < 4; ++c) {
                    const Opd lo = g.tv(), hi = g.tv();
                    g.valu(VOp::kMaxF, lo, H(kInl0), v[c]);
                    g.valu(VOp::kMinF, hi, H(kInlF1), lo);
                    v[c] = hi;
                }
            const uint16_t fl = static_cast<uint16_t>(kFVm | (done ? kFDone : 0));
            uint8_t en = 0xF;
            VOp pk = VOp::kPkrtz;
            switch (e.fmt) {
                case kGcnSpi32R: en = 0x1; break;
                case kGcnSpi32Gr: en = 0x3; break;
                case kGcnSpi32Ar: en = 0x9; break;
                case kGcnSpi32Abgr: break;
                case kGcnSpiUnorm16Abgr: pk = VOp::kPknormU16; break;
                case kGcnSpiSnorm16Abgr: pk = VOp::kPknormI16; break;
                case kGcnSpiUint16Abgr: pk = VOp::kPkU16U32; break;
                case kGcnSpiSint16Abgr: pk = VOp::kPkI16I32; break;
                default: break; // FP16_ABGR
            }
            if (e.fmt <= kGcnSpi32Ar || e.fmt == kGcnSpi32Abgr) {
                g.exp(e.target, v, en, fl);
                return;
            }
            const Opd lo = g.tv(), hi = g.tv();
            g.valu(pk, lo, v[0], v[1]);
            g.valu(pk, hi, v[2], v[3]);
            const Opd pv[4] = {lo, hi, {}, {}};
            g.exp(e.target, pv, 0xF, static_cast<uint16_t>(fl | kFCompr));
        };
        if (depth_idx < 0 && mask_idx >= 0) { // MRTZ of the sample mask alone: UINT16_ABGR, B in vsrc1 (radeonsi)
            const Opd v[4] = {{}, R(g.io_reg(g.out_vr, static_cast<uint32_t>(mask_idx), 0)), {}, {}};
            g.exp(8u, v, 0xC, static_cast<uint16_t>(kFVm | kFCompr | (exps.empty() ? kFDone : 0)));
        } else if (depth_idx >= 0 || mask_idx >= 0) { // MRTZ: depth in R, the sample mask in B (SPI_SHADER_32_ABGR)
            Opd v[4] = {};
            if (depth_idx >= 0) v[0] = R(g.io_reg(g.out_vr, static_cast<uint32_t>(depth_idx), 0));
            if (mask_idx >= 0) v[2] = R(g.io_reg(g.out_vr, static_cast<uint32_t>(mask_idx), 0));
            const uint8_t en = static_cast<uint8_t>((depth_idx >= 0 ? 1u : 0u) | (mask_idx >= 0 ? 4u : 0u));
            g.exp(8u, v, en, static_cast<uint16_t>(kFVm | (exps.empty() ? kFDone : 0)));
        } else if (exps.empty()) {
            const Opd v[4] = {};
            g.exp(9u, v, 0x0, kFVm | kFDone); // NULL target
        }
        for (uint32_t k = 0; k < exps.size(); ++k) emit_mrt(exps[k], k + 1u == exps.size());
    }
    g.sopp(kPEnd);
    if (!g.ok) return false;

    // Constant and storage buffer V#s in the prologue
    {
        Vec<MInst> loads;
        auto load = [&](uint32_t v) {
            if (v == kNone) return;
            MInst m = g.remat[g.regs[v].remat];
            m.d = R(v);
            loads.push(m);
        };
        for (uint32_t v : g.cb_desc) load(v);
        for (uint32_t v : g.sb_desc) load(v);
        for (uint32_t v : g.im_desc) load(v);
        for (uint32_t v : g.im_geo) load(v);
        if (!loads.empty()) {
            MInst w;
            w.k = Mk::kSopp, w.op = kPWait, w.a = 0x007Fu;
            loads.push(w);
        }
        if (!insert_at(g, g.prologue_end, loads)) return false;
    }

    // Temps read before any write hold 0, as in the IR
    {
        Alloc pre(g);
        if (!pre.liveness()) return false;
        Vec<MInst> zero;
        for (uint32_t v = 0; v < g.regs.size() && v / 32u < pre.entry.size(); ++v) {
            if (!(pre.entry[v / 32u] >> (v % 32u) & 1u) || g.regs[v].fixed >= 0 || (g.regs[v].flags & kRegWhole)) continue;
            for (uint8_t k = 0; k < g.regs[v].size; ++k) {
                MInst m;
                m.k = Mk::kCopy, m.d = R(v, k), m.s[0] = L(0);
                if (!zero.push(m)) return false;
            }
        }
        if (!insert_at(g, g.prologue_end, zero)) return false;
    }

    // Addressable SGPRs (Mesa ac_gpu_info / ACO get_addr_regs_from_waves): 104 on GFX6-7, 102 on GFX8, 94 with
    // the Tonga/Iceland SGPR init bug; two stay free for long jumps
    const uint32_t s_addr = opts.sgpr_init_bug ? 94u : gen == GcnGen::kVi ? 102u : 104u;
    Alloc a(g);
    a.s_limit = s_addr - 2u;
    // all waves of a workgroup share one CU: 256 VGPRs per SIMD for the waves each of the 4 SIMDs takes
    if (g.cs) {
        const uint32_t waves = (ir.local_size[0] * ir.local_size[1] * ir.local_size[2] + 63u) / 64u;
        a.v_limit = (256u / ((waves + 3u) / 4u)) & ~3u;
    }
    if (!a.run() || !g.ok) return false;
    out_meta.scratch_lane_bytes = g.scratch_lane + a.nslots * 4u;
    Enc e{g, a, out_prog, {}, {}, {}, 0, false};
    e.pair = (a.s_used + 1u) & ~1u;
    if (e.pair < hw_sgprs) e.pair = hw_sgprs;
    if (!e.run()) return false;

    uint32_t vg = a.v_used > hw_vgprs ? a.v_used : hw_vgprs;
    uint32_t sg = a.s_used > hw_sgprs ? a.s_used : hw_sgprs;
    if (e.long_used) sg = e.pair + 2u;
    // VCC counts (ACO get_extra_sgprs); allocation granules of 8 (GFX6-7) and 16 (GFX8) SGPRs, 4 VGPRs
    const uint32_t gran = gen == GcnGen::kVi ? 16u : 8u;
    sg = ((sg + 2u + gran - 1u) / gran) * gran;
    if (opts.sgpr_init_bug) sg = 96u;
    out_meta.num_sgprs = sg;
    out_meta.num_vgprs = (vg + 3u) & ~3u;
    // LDS per workgroup (Mesa lds_size_per_workgroup)
    return !g.cs || out_meta.lds_bytes <= (gen == GcnGen::kSi ? 32768u : 65536u);
}

} // namespace fb::gcn
