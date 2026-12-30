// AMD RDNA instruction encodings, wave32
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/amd-rdna/rdna_cg.h"

namespace fb::rdna::isa {

// AMD RDNA 1/2/3 Shader ISA, instruction formats and opcode tables. ALU operands
// in SRC0 use the hardware selector space, VGPR-only fields take register numbers.
constexpr uint32_t v(uint32_t reg) { return 256u + reg; }
// VS InstanceID with DrawState::instance_id: VGPR3 of the legacy VS
// (VGPR_COMP_CNT 3), VGPR8 of the GFX11 NGG stage (ES_VGPR_COMP_CNT 3).
constexpr uint32_t instance_vgpr(bool gfx11) { return gfx11 ? 8 : 3; }
constexpr uint32_t kVcc = 106, kExec = 126, kZero = 128, kOne = 129, kMinusOne = 193, kLit = 255;

enum Vop1 : uint32_t {
    F64ToF32 = 15, F32ToF64 = 16,
    Mov = 1, I2F = 5, U2F = 6, F2U = 7, F2I = 8, Trunc = 33, Ceil = 34, Round = 35, Floor = 36,
    Exp = 37, Log = 39, Rcp = 42, Rsq = 46, Sqrt = 51, Sin = 53, Cos = 54, Not = 55,
};
enum Vop2 : uint32_t {
    Select = 1, Add = 3, Sub = 4, Mul = 8, Min = 15, Max = 16, IMin = 17, IMax = 18, UMin = 19, UMax = 20,
    UShr = 22, IShr = 24, Shl = 26, And = 27, Or = 28, Xor = 29, IAdd = 37, ISub = 38, PackF16 = 47,
};
enum Cmp : uint32_t {
    FLt = 1, FEq = 2, FLe = 3, FGt = 4, FGe = 6, FNe = 13, // unordered or not equal
    DLt = 33, DEq = 34, DGe = 38, DNe = 45,
    ILt = 129, IEq = 130, IGt = 132, INe = 133, IGe = 134, ULt = 193, UGt = 196, UGe = 198,
};

struct Encoder {
    Isa target;
    gpu::Vec<uint32_t>& code;
    bool ok = true;

    bool gfx11() const { return is_gfx11_plus(target); }
    bool gfx12() const { return target == Isa::kGfx12; }

    void word(uint32_t w) {
        if (ok) ok = code.size() < gpu::shader::kMaxCode && code.push(w);
    }

    void v1(Vop1 op, uint32_t dst, uint32_t a) {
        word(0x7e000000u | dst << 17 | op << 9 | a);
        // GFX11 VALUTransUseHazard: the next VALU may immediately consume
        // this result. Wait for VA_VDST before any such consumer.
        if (gfx11() && op >= Exp && op <= Cos) word(0xbf880fffu);
    }
    void v2(Vop2 op, uint32_t dst, uint32_t a, uint32_t b) {
        uint32_t n = op;
        if (gfx11() && (op == UShr || op == IShr || op == Shl)) n = op == Shl ? 24 : op == UShr ? 25 : 26;
        // GFX12 replaces V_MIN_F32(15)/V_MAX_F32(16) with V_MIN_NUM_F32(21)/V_MAX_NUM_F32(22).
        if (gfx12() && (op == Min || op == Max)) n = op == Min ? 21u : 22u;
        word(n << 25 | dst << 17 | b << 9 | a);
    }
    void cmp(Cmp op, uint32_t a, uint32_t b) {
        uint32_t n = op;
        if (gfx11()) n = (op < ILt ? 16u : op < ULt ? 64u : 72u) + (op & 15u);
        word(0x7c000000u | n << 17 | b << 9 | a);
    }
    // Wave32 lane index plus base. V_MBCNT_LO_U32_B32 has two sources:
    // leave SRC2 clear, even when SRC1 is the inline zero selector.
    void lane_id(uint32_t dst, uint32_t base = kZero) {
        word((gfx11() ? 0xd71f0000u : 0xd7650000u) | dst);
        word(base << 9 | kMinusOne);
    }
    void mul_lo(uint32_t dst, uint32_t a, uint32_t b) {
        word((gfx11() ? 0xd72c0000u : 0xd5690000u) | dst);
        word(v(b) << 9 | a);
    }
    void mul_hi_imm(uint32_t dst, uint32_t bits, uint32_t b) { // V_MUL_HI_U32 dst, bits, vb
        const uint32_t a = selector(bits);
        word((gfx11() ? 0xd72d0000u : 0xd56a0000u) | dst);
        word(v(b) << 9 | a);
        if (a == kLit) word(bits);
    }
    void scale(uint32_t dst, uint32_t mask_dst, uint32_t value, uint32_t den, uint32_t num) {
        word((gfx11() ? 0xd6fc0000u : 0xd56d0000u) | mask_dst << 8 | dst); // V_DIV_SCALE_F32
        word(v(value) | v(den) << 9 | v(num) << 18);
    }
    void fma(uint32_t dst, uint32_t a, uint32_t b, uint32_t c, bool neg_a = false) {
        word((gfx11() ? 0xd6130000u : 0xd54b0000u) | dst);
        word(v(a) | v(b) << 9 | c << 18 | (neg_a ? 1u << 29 : 0u));
    }
    // 0: V_CUBEID_F32, 1: V_CUBESC_F32, 2: V_CUBETC_F32, 3: V_CUBEMA_F32
    void cube(uint32_t kind, uint32_t dst, uint32_t x, uint32_t y, uint32_t z) {
        word(((gfx11() ? 0xd60cu : 0xd544u) + kind) << 16 | dst);
        word(v(x) | v(y) << 9 | v(z) << 18);
    }
    void finish_div(uint32_t dst, uint32_t rem, uint32_t recip, uint32_t q, uint32_t den, uint32_t num) {
        word((gfx11() ? 0xd6370000u : 0xd56f0000u) | rem); // V_DIV_FMAS_F32
        word(v(rem) | v(recip) << 9 | v(q) << 18);
        word((gfx11() ? 0xd6270000u : 0xd55f0000u) | dst); // V_DIV_FIXUP_F32
        word(v(rem) | v(den) << 9 | v(num) << 18);
    }
    void copy(uint32_t dst, uint32_t src) {
        if (dst != src) v1(Mov, dst, v(src));
    }
    static uint32_t selector(uint32_t bits) {
        if (bits <= 64) return kZero + bits;
        if (bits >= 0xfffffff0u) return 192u - bits;
        switch (bits & 0x7fffffffu) {
        case 0x3f000000u: return 240 + (bits >> 31);
        case 0x3f800000u: return 242 + (bits >> 31);
        case 0x40000000u: return 244 + (bits >> 31);
        case 0x40800000u: return 246 + (bits >> 31);
        default: return bits == 0x3e22f983u ? 248 : kLit; // 1 / (2*pi)
        }
    }
    void imm(uint32_t dst, uint32_t bits) {
        const uint32_t a = selector(bits);
        v1(Mov, dst, a);
        if (a == kLit) word(bits);
    }
    void cmp_imm(Cmp op, uint32_t bits, uint32_t b) {
        const uint32_t a = selector(bits);
        cmp(op, a, b);
        if (a == kLit) word(bits);
    }
    void v2_imm(Vop2 op, uint32_t dst, uint32_t bits, uint32_t b) {
        const uint32_t a = selector(bits);
        v2(op, dst, a, b);
        if (a == kLit) word(bits);
    }

    void smov(uint32_t dst, uint32_t src) { word((gfx11() ? 0xbe800000u : 0xbe800300u) | dst << 16 | src); }
    void and_not(uint32_t dst, uint32_t a, uint32_t b) {
        word((gfx11() ? 0x91000000u : 0x8a000000u) | dst << 16 | b << 8 | a);
    }
    void mask(uint32_t save) { // S_AND_SAVEEXEC_B32
        word((gfx11() ? 0xbe802000u : 0xbe803c00u) | save << 16 | kVcc);
    }
    void narrow() { word(gfx11() ? 0x8b7e6a7eu : 0x877e6a7eu); } // EXEC &= VCC
    void before_branch() {
        // GFX10.1 LdsBranchVmemWARHazard. A branch between DS and VMEM
        // (either order) needs VS_CNT = 0 even when both accesses are reads.
        if (target == Isa::kGfx101) word(0xbbfd0000u);
    }
    void repeat(size_t start, bool scc = false) {
        before_branch();
        const size_t back = code.size() + 1 - start;
        if (back > 32768u) ok = false;
        // S_CBRANCH_SCC1 or S_CBRANCH_EXECNZ
        const uint32_t op = scc ? (gfx11() ? 0xbfa20000u : 0xbf850000u) : (gfx11() ? 0xbfa60000u : 0xbf890000u);
        word(op | static_cast<uint16_t>(0u - back));
    }
    void count_down(size_t start) {
        word(0x808b810bu); // S_SUB_U32 s11, s11, 1
        word(0xbf07800bu); // S_CMP_LG_U32 s11, 0
        repeat(start, true);
    }
    void vote_any(uint32_t dst) {
        word(gfx11() ? 0x8b0b6a7eu : 0x870b6a7eu); // S_AND_B32 s11, exec_lo, vcc_lo
        word(gfx11() ? 0x980b80c1u : 0x850b80c1u); // S_CSELECT_B32 s11, -1, 0
        v1(Mov, dst, 11);
    }
    void barrier() {
        before_branch();
        // Uniform workgroup control flow can pass through an inactive branch.
        if (gfx12()) {
            // GFX12 split barrier: S_CBRANCH_EXECZ +2, S_BARRIER_SIGNAL -1, S_BARRIER_WAIT -1
            word(0xbfa50002u);
            word(0xbe804ec1u);
            word(0xbf94ffffu);
            return;
        }
        word(gfx11() ? 0xbfa50001u : 0xbf880001u); // S_CBRANCH_EXECZ +1
        word(gfx11() ? 0xbfbd0000u : 0xbf8a0000u);
    }
    void end() { word(gfx11() ? 0xbfb00000u : 0xbf810000u); }

    // Position, GFX10 parameter and colour exports. DONE only on the last
    // position and colour. GFX10 colour exports also set the valid mask bit,
    // which GFX11/GFX12 removed. GFX11/GFX12 have no parameter exports.
    void export4(uint32_t target, uint32_t first, bool done) {
        if (gfx11() && target >= 32) ok = false;
        const uint32_t flags = done ? (target == 0 && !gfx11() ? 0x1800u : 0x800u) : 0;
        word(0xf800000fu | target << 4 | flags);
        word(first | (first + 1) << 8 | (first + 2) << 16 | (first + 3) << 24);
    }
    void export4(uint32_t target, uint32_t first) {
        export4(target, first, target == 0 || target == 12);
    }
    void wait_vm() { word(gfx12() ? 0xbfc00000u : gfx11() ? 0xbf8903f7u : 0xbf8c3f70u); } // S_WAIT_LOADCNT 0 on GFX12
    void wait_sample() { word(gfx12() ? 0xbfc20000u : gfx11() ? 0xbf8903f7u : 0xbf8c3f70u); } // S_WAIT_SAMPLECNT 0 on GFX12
    void wait_vs() { word(gfx12() ? 0xbfc10000u : gfx11() ? 0xbc7c0000u : 0xbbfd0000u); } // S_WAIT_STORECNT 0 on GFX12
    void wait_exp() { word(gfx12() ? 0xbfc40000u : 0xbf89fff0u); } // S_WAIT_EXPCNT 0 on GFX12
    void wait_km() { word(gfx12() ? 0xbfc70000u : gfx11() ? 0xbf89fc07u : 0xbf8cc07fu); } // S_WAIT_KMCNT 0 on GFX12
    void wait_ds() { word(gfx12() ? 0xbfc60000u : gfx11() ? 0xbf89fc07u : 0xbf8cc07fu); } // S_WAIT_DSCNT 0 on GFX12

    // SMEM load: opc 0=b32, 1=b64, 2=b128, 3=b256. GFX12 moves opcode to bits [20:13].
    void sload(uint32_t opc, uint32_t sdst, uint32_t sbase, uint32_t off, uint32_t soff = 0xffu) {
        word(0xf4000000u | (opc << (gfx12() ? 13 : 18)) | (sdst << 6) | (sbase >> 1));
        const uint32_t s = soff == 0xffu ? (gfx11() ? 0x7cu : 0x7du) : soff;
        word((s << 25) | (off & 0xffffffu));
    }

    // GFX12 3-dword VBUFFER encoding (0xc4...): replaces MUBUF on RDNA 4.
    void vbuffer(uint32_t opc, uint32_t vdata, uint32_t vaddr, uint32_t srsrc_sgpr, uint32_t soff, uint32_t off,
                 bool idxen, bool offen, uint32_t cpol) {
        word(0xc4000000u | (opc << 14) | (soff & 0x7fu));
        word((idxen ? 1u << 31 : 0u) | (offen ? 1u << 30 : 0u) | (1u << 23) | ((cpol & 0x1fu) << 18) |
             ((srsrc_sgpr & 0x7fu) << 9) | (vdata & 0xffu));
        word(((off & 0xffffffu) << 8) | (vaddr & 0xffu));
    }

    // GFX11 NGG passthrough primitive shader, radeonsi's merged GS layout:
    // s3 = merged wave info, s5 = attribute ring offset in 512 B units,
    // user SGPRs s[8:11] stage data and s[12:15] the attribute ring V#,
    // v0 = the packed primitive, v5 = vertex ID. VGT_SHADER_STAGES_EN sets
    // PRIMGEN_PASSTHRU_NO_MSG, so no GS_ALLOC_REQ precedes the exports.
    // Afterwards s[0:3] hold the stage data, s4 the vertex lanes (EXEC),
    // s5 the ring byte offset, s6 the wave's first subgroup thread,
    // s[100:103] the ring V# and v0 the vertex ID.
    static constexpr uint32_t kRingDesc = 100;
    void lane_mask(uint32_t dst, uint32_t count, uint32_t tmp) {
        word(0x95008000u | tmp << 16 | count); // S_BFM_B32 tmp, count, 0
        word(0xbf0d8500u | count); // S_BITCMP1_B32 count, 5
        word(0x980000c1u | dst << 16 | tmp << 8); // S_CSELECT_B32 dst, -1, tmp
    }
    void ngg_begin(bool sbuf = false, bool samp = false) {
        word(0x9306ff03u); word(0x00040018u); // S_BFE_U32 s6, s3, wave ID
        word(0x84068506u); // S_LSHL_B32 s6, s6, 5
        word(0x9307ff03u); word(0x00080008u); // S_BFE_U32 s7, s3, primitive count
        lane_mask(kExec, 7, 1);
        word(0xbfa50002u); // S_CBRANCH_EXECZ over the export
        word(0xf8000941u); word(0); // EXP PRIM v0 DONE
        // The export reads v0 after issue; v0 is overwritten below.
        wait_exp();
        word(0x8b07ff03u); word(0xffu); // S_AND_B32 s7, s3, vertex count
        lane_mask(4, 7, 1);
        smov(kExec, 4);
        word(0x8b05ff05u); word(0x7fffu); // S_AND_B32 s5, s5, 0x7fff
        word(0x84058905u); // S_LSHL_B32 s5, s5, 9
        for (uint32_t i = 0; i < 4; i += 2) {
            word(0xbe800108u | i << 16 | (8 + i)); // S_MOV_B64 s[i:i+1], s[8+i:9+i]
            word(0xbe80010cu | (kRingDesc + i) << 16 | i); // S_MOV_B64 s[100+i:], s[12+i:]
        }
        if (sbuf) word(0xbe800110u | 8u << 16); // S_MOV_B64 s[8:9], s[16:17] (VS SSBO table)
        if (samp) word(0xbe800112u | 10u << 16); // S_MOV_B64 s[10:11], s[18:19] (VS image table)
        v1(Mov, 0, v(5));
    }
    // The attribute ring stores complete before the position export, as
    // radeonsi does for the GFX11 attribute ring ordering erratum.
    // Parameter n goes to the n-th 16-byte slot of the vertex's ring record.
    void ngg_end(uint32_t pos, const uint32_t* params, uint32_t count, uint32_t tmp,
                 uint32_t pos1 = 0, uint32_t pos2 = 0) {
        if (count > 32) ok = false;
        smov(kExec, 4);
        const uint32_t pos_dw = 2u + (pos1 ? 2u : 0u) + (pos2 ? 2u : 0u);
        const uint32_t st_dw = gfx12() ? 3u : 2u;
        word(0xbfa50000u | (3u + pos_dw + st_dw * count)); // S_CBRANCH_EXECZ to S_ENDPGM
        lane_id(tmp, 6); // s6 holds the wave base
        for (uint32_t n = 0; n < count; ++n) {
            if (gfx12()) {
                vbuffer(0x1d, params[n], tmp, kRingDesc, 5, 16 * n, true, false, 0); // BUFFER_STORE_B128 IDXEN
            } else {
                word(0xe0740000u | 16 * n); // BUFFER_STORE_B128 IDXEN, swizzled by the V#
                word(0x05800000u | (kRingDesc / 4) << 16 | params[n] << 8 | tmp); // SOFFSET = s5
            }
        }
        wait_vs();
        export4(12, pos, !pos1 && !pos2);
        if (pos1) export4(13, pos1, !pos2);
        if (pos2) export4(14, pos2, true);
        end();
    }
    void ngg_end(uint32_t pos, uint32_t param, uint32_t tmp) { ngg_end(pos, &param, 1, tmp); }

    // Parameter interpolation for one channel with perspective I,J in
    // v[ij:ij+1] and M0 holding the primitive mask. GFX10 reads the plane
    // coefficients with V_INTERP_*. GFX11 loads them into the four lanes of
    // each quad with LDS_PARAM_LOAD, so all quad lanes must be active and
    // dst must differ from scratch. Flat takes the provoking vertex's P0.
    static constexpr uint32_t kLiveMask = 20;
    void interp_begin(uint32_t prim_mask) {
        smov(gfx11() ? 125 : 124, prim_mask); // M0
        if (!gfx11()) return;
        smov(kLiveMask, kExec);
        word(0xbefe1c7eu); // S_WQM_B32 exec_lo, exec_lo
    }
    void interp_end() {
        if (gfx11()) smov(kExec, kLiveMask);
    }
    void interpolate(uint32_t dst, uint32_t attr, uint32_t chan, bool flat, uint32_t ij, uint32_t scratch) {
        if (!gfx11()) {
            const uint32_t ins = 0xc8000000u | dst << 18 | attr << 10 | chan << 8;
            if (flat) word(ins | 2u << 16 | 2u); // V_INTERP_MOV_F32 P0
            else {
                word(ins | ij); // V_INTERP_P1_F32
                word(ins | 1u << 16 | (ij + 1)); // V_INTERP_P2_F32
            }
            return;
        }
        if (dst == scratch || attr > 63) ok = false;
        word(0xce000000u | attr << 10 | chan << 8 | scratch); // LDS_PARAM_LOAD, WAIT_VA_VDST 0
        if (flat) {
            wait_exp();
            word(0x7e0002fau | dst << 17); word(0xff000000u | scratch); // V_MOV_B32 DPP quad_perm [0,0,0,0]
            return;
        }
        // V_INTERP_P10_F32 dst, P10, I, P0 and V_INTERP_P2_F32 dst, P20, J, dst, WAIT_EXP 0.
        word(0xcd000000u | dst); word(v(scratch) | v(ij) << 9 | v(scratch) << 18);
        word(0xcd010000u | dst); word(v(scratch) | v(ij + 1) << 9 | v(dst) << 18);
    }

    // DPP16 quad permutation of src0, fetching inactive lanes.
    void dpp(uint32_t op_word, uint32_t src, uint32_t perm) {
        word(op_word | 0xfau);
        word(src | perm << 8 | 1u << 18 | 0xffu << 24);
    }
    void quad_diff(uint32_t dst, uint32_t src, uint32_t tmp, bool y) {
        dpp(0x7e000000u | tmp << 17 | Mov << 9, src, y ? 0x44 : 0xa0); // lanes 0,1,0,1 or 0,0,2,2
        dpp(Sub << 25 | dst << 17 | tmp << 9, src, y ? 0xee : 0xf5); // lanes 2,3,2,3 or 1,1,3,3
    }

    // Every memory instruction completes before the next use of its address,
    // descriptor or data. Stores have a separate VSCNT since RDNA 1; GFX12 splits waitcnts.
    void wait_lgkm() {
        if (gfx12()) {
            wait_km();
            wait_ds();
        } else {
            word(gfx11() ? 0xbf89fc07u : 0xbf8cc07fu);
        }
    }
    void descriptor_from(uint32_t base_sgpr, uint32_t binding) {
        sload(2, 12, base_sgpr, binding * 16u); // S_LOAD_B128 s[12:15], s[base:base+1]
        wait_km();
    }
    void descriptor(bool uniform, uint32_t binding) {
        descriptor_from(uniform ? 2u : 0u, binding);
    }
    void buffer(gpu::shader::Op op, gpu::shader::AtomOp atom, uint32_t addr, uint32_t data) {
        using gpu::shader::Op;
        // MUBUF/VBUFFER OFFEN, V# s[12:15], SOFFSET = 0/null. GLC+DLC (GFX12 TH_LOAD_BYPASS|SCOPE_SYS)
        // bypasses per-CU/array caches on loads; TH_ATOMIC_RETURN on atomics requests old value.
        constexpr uint32_t offsets[] = {2, 5, 7, 6, 8, 9, 10, 11, 0, 1};
        const bool store = op == Op::kStG;
        if (gfx12()) {
            const uint32_t opc = op == Op::kLdG ? 0x14u : store ? 0x1au : (0x33u + offsets[static_cast<unsigned>(atom)]);
            const uint32_t cpol = op == Op::kLdG ? 0x0fu : store ? 0x00u : 0x04u; // 0x0f: BYPASS|SYS, 0x04: ATOMIC_RETURN
            vbuffer(opc, data, addr, 12, 0x7c, 0, false, true, cpol);
            if (store) wait_vs();
            else wait_vm();
            return;
        }
        if (op == Op::kLdG) word(gfx11() ? 0xe0506000u : 0xe030d000u);
        else if (store) word(gfx11() ? 0xe0680000u : 0xe0701000u);
        else word((gfx11() ? 0xe0cc4000u : 0xe0c05000u) + (offsets[static_cast<unsigned>(atom)] << 18));
        word((gfx11() ? 0x80430000u : 0x80030000u) | data << 8 | addr);
        if (store) wait_vs();
        else wait_vm();
    }
    void ds(gpu::shader::Op op, gpu::shader::AtomOp atom, uint32_t addr, uint32_t dst, uint32_t data, uint32_t cmpval) {
        using gpu::shader::Op;
        constexpr uint32_t ops[] = {32, 37, 38, 39, 40, 41, 42, 43, 45, 48};
        const uint32_t n = op == Op::kLdS ? 54 : op == Op::kStS ? 13 : ops[static_cast<unsigned>(atom)];
        word(0xd8000000u | n << 18);
        // DS_CMPST takes the comparison first, BUFFER_ATOMIC_CMPSWAP takes it second.
        const bool cas = op == Op::kAtomS && atom == gpu::shader::AtomOp::kCmpXchg;
        word(dst << 24 | (cas ? data << 16 | cmpval << 8 : data << 8) | addr);
        wait_ds();
    }
};

} // namespace fb::rdna::isa
