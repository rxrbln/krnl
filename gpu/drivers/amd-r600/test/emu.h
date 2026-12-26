// Model of an AMD R600/R700 (TeraScale 1) card for host tests of the amd-r600 driver: MMIO, command processor and
// PM4, cache coherency, and the pipeline VGT, PA, SC, SPI, SQ (sq.h), SX, DB and CB
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Sources: R6xx/R7xx 3D programming guide rev 1.0 (2009), R6xx 3D registers (2009), RV630 register reference guide
// 42589 rev 1.01 and the R600/R700 ISA. Rules found only in other sources are marked UNVERIFIED with that source.
#pragma once

#include "sq.h"
#include "tiling.h"

#include <array>
#include <list>
#include <set>
#include <unordered_map>

namespace emu::r600 {

enum class Chip : uint8_t { kR600, kRv610, kRv630, kRv670, kRv620, kRv635, kRs780, kRs880, kRv770, kRv730, kRv710, kRv740 };

struct ChipInfo {
    const char* name;
    bool r700;
    uint32_t wave;                   // UNVERIFIED: mesa r600_pipe_common.h:947 r600_wavefront_size
    uint32_t pipes, simds, backends; // fused units; UNVERIFIED: linux radeon r600.c:2005, rv770.c:1192
};

inline const ChipInfo& chip_info(Chip c) {
    static const ChipInfo k[] = {
        {"R600", false, 64, 4, 4, 4},  {"RV610", false, 16, 1, 2, 1},  {"RV630", false, 32, 2, 3, 1},
        {"RV670", false, 64, 4, 4, 4}, {"RV620", false, 16, 1, 2, 1},  {"RV635", false, 32, 2, 3, 1},
        {"RS780", false, 16, 1, 2, 1}, {"RS880", false, 16, 1, 2, 1},  {"RV770", true, 64, 4, 10, 4},
        {"RV730", true, 32, 2, 8, 2},  {"RV710", true, 32, 2, 2, 1},   {"RV740", true, 64, 4, 8, 4},
    };
    return k[static_cast<uint32_t>(c)];
}

// Register byte addresses
namespace mm {
constexpr uint32_t kR600McVmFbLocation = 0x2180, kR700McVmFbLocation = 0x2024; // UNVERIFIED: linux r600d.h, rv770d.h
constexpr uint32_t kR600Ramcfg = 0x2408, kR700Ramcfg = 0x2760;                 // UNVERIFIED: linux r600d.h, rv770d.h
constexpr uint32_t kConfigMemsize = 0x5428;                                    // RV630 RRG 2-52
constexpr uint32_t kHdpDebug1 = 0x2f34, kHdpMemCoherencyFlushCntl = 0x5480;   // UNVERIFIED: linux r600.c:4378
constexpr uint32_t kHdpTilingConfig = 0x2f3c;                                  // UNVERIFIED: linux r600d.h
constexpr uint32_t kDcpTilingConfig = 0x6ca0;                                  // RV630 RRG 2-249
constexpr uint32_t kGrbmStatus = 0x8010, kGrbmSoftReset = 0x8020;
constexpr uint32_t kCpMeCntl = 0x86d8, kCpRbRptr = 0x8700;
constexpr uint32_t kCpRbBase = 0xc100, kCpRbCntl = 0xc104, kCpRbRptrWr = 0xc108, kCpRbRptrAddr = 0xc10c,
                   kCpRbRptrAddrHi = 0xc110, kCpRbWptr = 0xc114;
constexpr uint32_t kCpPfpUcodeAddr = 0xc150, kCpPfpUcodeData = 0xc154, kCpMeRamRaddr = 0xc158,
                   kCpMeRamWaddr = 0xc15c, kCpMeRamData = 0xc160;
constexpr uint32_t kScratchReg0 = 0x8500, kScratchUmsk = 0x8540, kScratchAddr = 0x8544;
constexpr uint32_t kCcGcShaderPipeConfig = 0x8950, kCcRbBackendDisable = 0x98f4, kGbTilingConfig = 0x98f0;
constexpr uint32_t kVgtPrimitiveType = 0x8958, kVgtIndexType = 0x895c, kVgtNumInstances = 0x8974;
constexpr uint32_t kTaCntlAux = 0x9508;
constexpr uint32_t kSqAluConstBufferSizePs = 0x28140, kSqAluConstBufferSizeVs = 0x28180,
                   kSqAluConstCachePs = 0x28940, kSqAluConstCacheVs = 0x28980, kSqAluConstBufferSizeGs = 0x281c0,
                   kSqAluConstCacheGs = 0x289c0;
// Geometry shader rings: base and size in 256 bytes (R6xx registers SQ_ESGS_RING_*, SQ_GSVS_RING_*)
constexpr uint32_t kSqEsgsRingBase = 0x8c40, kSqEsgsRingSize = 0x8c44, kSqGsvsRingBase = 0x8c48, kSqGsvsRingSize = 0x8c4c;
constexpr uint32_t kSqConfig = 0x8c00, kSqGprResourceMgmt1 = 0x8c04, kSqGprResourceMgmt2 = 0x8c08,
                   kSqStackResourceMgmt1 = 0x8c10, kSqStackResourceMgmt2 = 0x8c14, kWaitUntil = 0x8040;
constexpr uint32_t kTdPsBorder = 0xa400, kTdVsBorder = 0xa600, kTdGsBorder = 0xa800; // 16 bytes per sampler

constexpr uint32_t kDbDepthSize = 0x28000, kDbDepthView = 0x28004, kDbDepthBase = 0x2800c, kDbDepthInfo = 0x28010;
constexpr uint32_t kScreenScissorTl = 0x28030, kScreenScissorBr = 0x28034;
constexpr uint32_t kCbColor0Base = 0x28040, kCbColor0Size = 0x28060, kCbColor0View = 0x28080,
                   kCbColor0Info = 0x280a0, kCbColor0Tile = 0x280c0, kCbColor0Frag = 0x280e0, kCbColor0Mask = 0x28100;
constexpr uint32_t kPaScAaSampleLocs2s = 0x8b40, kPaScAaSampleLocsMctx = 0x28c1c;
constexpr uint32_t kDbAlphaToMask = 0x28d44, kCbShaderControl = 0x287a0; // UNVERIFIED: Mesa r600d.h
constexpr uint32_t kWindowOffset = 0x28200, kWindowScissorTl = 0x28204, kWindowScissorBr = 0x28208,
                   kClipRectRule = 0x2820c;
constexpr uint32_t kCbTargetMask = 0x28238, kCbShaderMask = 0x2823c;
constexpr uint32_t kGenericScissorTl = 0x28240, kGenericScissorBr = 0x28244, kVportScissor0Tl = 0x28250,
                   kVportScissor0Br = 0x28254;
constexpr uint32_t kPaScVportZmin0 = 0x282d0, kPaScVportZmax0 = 0x282d4;
constexpr uint32_t kSxMisc = 0x28350;
constexpr uint32_t kVgtMaxVtxIndx = 0x28400, kVgtMinVtxIndx = 0x28404, kVgtIndxOffset = 0x28408;
constexpr uint32_t kSxAlphaTestControl = 0x28410, kCbBlendRed = 0x28414, kDbStencilRefMask = 0x28430,
                   kDbStencilRefMaskBf = 0x28434, kSxAlphaRef = 0x28438;
constexpr uint32_t kPaClVportXscale = 0x2843c; // XSCALE, XOFFSET, YSCALE, YOFFSET, ZSCALE, ZOFFSET
constexpr uint32_t kSpiVsOutId0 = 0x28614, kSpiPsInputCntl0 = 0x28644, kSpiVsOutConfig = 0x286c4,
                   kSpiPsInControl0 = 0x286cc, kSpiPsInControl1 = 0x286d0, kSpiInterpControl0 = 0x286d4,
                   kSpiFogCntl = 0x286dc;
constexpr uint32_t kCbBlend0Control = 0x28780;
constexpr uint32_t kDbDepthControl = 0x28800, kCbBlendControl = 0x28804, kCbColorControl = 0x28808,
                   kDbShaderControl = 0x2880c;
constexpr uint32_t kPaClClipCntl = 0x28810, kPaSuScModeCntl = 0x28814, kPaClVteCntl = 0x28818;
constexpr uint32_t kSqPgmStartPs = 0x28840, kSqPgmResourcesPs = 0x28850, kSqPgmExportsPs = 0x28854,
                   kSqPgmStartVs = 0x28858, kSqPgmResourcesVs = 0x28868, kSqPgmStartFs = 0x28894,
                   kSqPgmCfOffsetPs = 0x288cc, kSqPgmCfOffsetVs = 0x288d0;
constexpr uint32_t kSqPgmStartGs = 0x2886c, kSqPgmResourcesGs = 0x2887c, kSqPgmStartEs = 0x28880,
                   kSqPgmResourcesEs = 0x28890, kSqPgmCfOffsetGs = 0x288d4, kSqPgmCfOffsetEs = 0x288d8;
constexpr uint32_t kSqEsgsRingItemsize = 0x288a8, kSqGsvsRingItemsize = 0x288ac, kSqGsVertItemsize = 0x288c8;
constexpr uint32_t kVgtGsOutPrimType = 0x28a6c, kVgtPrimitiveIdEn = 0x28a84, kVgtGsMaxVertOut = 0x28b38;
constexpr uint32_t kVgtReuseOff = 0x28ab4;
constexpr uint32_t kVgtGsMode = 0x28a40, kPaScModeCntl = 0x28a4c, kPaScLineStipple = 0x28a0c;
constexpr uint32_t kDbRenderControl = 0x28d0c, kDbRenderOverride = 0x28d10;
constexpr uint32_t kPaScAaConfig = 0x28c04, kPaSuVtxCntl = 0x28c08, kCbClrcmpControl = 0x28c30,
                   kCbClrcmpSrc = 0x28c34, kCbClrcmpDst = 0x28c38, kCbClrcmpMsk = 0x28c3c, kPaScAaMask = 0x28c48;

constexpr uint32_t kVgtMultiPrimIbResetIndx = 0x2840c, kVgtMultiPrimIbResetEn = 0x28a94, kSpiInputZ = 0x286d8;
constexpr uint32_t kPaClVsOutCntl = 0x2881c, kPaSuPointSize = 0x28a00, kPaSuPointMinmax = 0x28a04, kPaSuLineCntl = 0x28a08,
                   kPaScLineCntl = 0x28c00;
constexpr uint32_t kPaClGbVertClipAdj = 0x28c0c, kPaClGbVertDiscAdj = 0x28c10, kPaClGbHorzClipAdj = 0x28c14,
                   kPaClGbHorzDiscAdj = 0x28c18;
constexpr uint32_t kPaSuPolyOffsetDbFmtCntl = 0x28df8, kPaSuPolyOffsetClamp = 0x28dfc,
                   kPaSuPolyOffsetFrontScale = 0x28e00; // FRONT_SCALE, FRONT_OFFSET, BACK_SCALE, BACK_OFFSET
constexpr uint32_t kPaClUcp0X = 0x28e20;               // 6 planes of X, Y, Z, W
// Stream out (UNVERIFIED: no R6xx document describes these; linux r600d.h:545-566, Mesa r600_streamout.c:13)
constexpr uint32_t kVgtStrmoutEn = 0x28ab0, kVgtStrmoutBufferSize0 = 0x28ad0, kVgtStrmoutBufferEn = 0x28b20;
constexpr uint32_t kCpStrmoutCntl = 0x8490; // OFFSET_UPDATE_DONE 0

constexpr uint32_t kAluConst = 0x30000, kResource = 0x38000, kSampler = 0x3c000, kCtlConst = 0x3cff0,
                   kLoopConst = 0x3e200, kBoolConst = 0x3e380, kRegEnd = 0x40000;
} // namespace mm

class Card {
public:
    // VRAM of element (x, y) of a 2D tiled surface: tests that read the card's tiles directly
    const uint8_t* tiled_at(uint64_t base, uint32_t pitch, uint32_t rows, uint32_t bpe, uint32_t tile_type, uint32_t x, uint32_t y) {
        Surf s;
        s.base = base, s.array_mode = k2DTiledThin1, s.tile_type = tile_type, s.pitch = pitch, s.height = rows, s.bpe = bpe;
        s.t = tiling();
        return vram.data() + surf_offset(s, x, y, 0);
    }
    std::vector<uint8_t> vram;
    std::function<void(const std::string&)> error;
    struct Counts {
        uint64_t kicks = 0, packets = 0, draws = 0, triangles = 0, culled = 0, quads = 0, pixels = 0, syncs = 0,
                 fences = 0, lines = 0, points = 0, so_prims = 0;
    } count;

    // ramcfg: MC_ARB_RAMCFG (R700) or RAMCFG (R600) as the memory controller reports it
    void reset(Chip c, size_t vram_bytes, uint64_t mc_base, uint32_t ramcfg) {
        *this = Card{};
        chip_ = c, mc_base_ = mc_base, ramcfg_ = ramcfg;
        vram.assign(vram_bytes, 0);
        regs_.assign(mm::kRegEnd / 4, 0);
        for (auto& d : dirty_) d.assign((vram_bytes + kLine - 1) / kLine, 0);
        order_.assign((vram_bytes + kLine - 1) / kLine, 0);
        me_ram_.assign(r700() ? 1360 : 1792 * 3, 0), me_set_.assign(me_ram_.size(), 0);
        pfp_ram_.assign(r700() ? 848 : 576, 0), pfp_set_.assign(pfp_ram_.size(), 0);
        regs_[mm::kCpMeCntl / 4] = kMeHalt | kPfpHalt;
        const ChipInfo& in = chip_info(c);
        regs_[mm::kCcGcShaderPipeConfig / 4] = (~((1u << in.pipes) - 1) & 0xffu) << 8 | (~((1u << in.simds) - 1) & 0xffu) << 16;
        regs_[mm::kCcRbBackendDisable / 4] = (~((1u << in.backends) - 1) & 0xffu) << 16; // fused backends; UNVERIFIED: linux r600.c:2124
    }

    Chip chip() const { return chip_; }
    bool r700() const { return chip_info(chip_).r700; }
    uint64_t mc_base() const { return mc_base_; }
    uint32_t reg(uint32_t addr) const { return regs_[addr / 4]; }
    const std::vector<uint32_t>& me_ram() const { return me_ram_; }
    const std::vector<uint32_t>& pfp_ram() const { return pfp_ram_; }
    uint64_t errors() const { return errors_; }

    // What the CPU reads now is what the GPU wrote: caches flushed, a fence after, the HDP read path flushed
    bool clean(std::string* why = nullptr) const {
        const char* w = dirty_lines_ ? "CB/DB/stream-out data not flushed" : unfenced_ ? "flush without a fence after it"
                        : hdp_stale_ ? "HDP not flushed after GPU writes (R6xx/R7xx 3D guide 4.5.1.2)" : nullptr;
        if (w && why) *why = w;
        return !w;
    }

    // One pixel through the pixel shader at start (an MC address) with gprs registers: inputs in GPR 0.., the
    // constant file cfile (256 x 4 dwords), texels by tex; false if the shader exported no colour 0
    // consts: kcache bank 0 of the PS, served from an address outside VRAM
    bool shade(uint64_t start, uint32_t gprs, const std::vector<std::array<float, 4>>& in, std::vector<uint32_t> consts,
               const std::function<bool(uint32_t res, float out[4])>& tex, float out[4]) {
        Stage s = stage(true);
        constexpr uint64_t kAt = uint64_t{1} << 40;
        consts.resize((consts.size() + 63) / 64 * 64);
        const uint64_t cb[16] = {kAt};
        const uint32_t lines[16] = {static_cast<uint32_t>(consts.size() / 64)};
        s.cbuf = cb, s.cbuf_size = lines;
        s.mem.at = [this, &consts](uint64_t a, uint64_t n) -> uint8_t* {
            if (a >= kAt && a - kAt + n <= consts.size() * 4) return reinterpret_cast<uint8_t*>(consts.data()) + (a - kAt);
            return at(a, n);
        };
        s.start = start, s.gprs = gprs, s.mem.read = nullptr; // no cache traffic of a real draw
        s.tex_override = [&](uint32_t res, uint32_t, uint32_t, float o[4]) { return tex(res, o); };
        Lanes l;
        l.resize(4);
        l.active = {1, 0, 0, 0};
        for (uint32_t i = 0; i < in.size(); ++i)
            for (int c = 0; c < 4; ++c) l.reg(0, i)[c] = sqi::fu(in[i][c]);
        bool got = false;
        s.exp = [&](uint32_t type, uint32_t base, uint32_t lane, const uint32_t v[4], uint32_t) {
            if (lane || type || base) return;
            for (int c = 0; c < 4; ++c) out[c] = sqi::uf(v[c]);
            got = true;
        };
        run(s, l);
        return got;
    }

    // BAR2: the 64 KiB register aperture; MM_INDEX/MM_DATA reach the rest and VRAM (RV630 RRG 2-50)
    uint32_t read(uint32_t off) {
        if (off >= 0x10000 || off & 3) return fail("MMIO read at " + sqi::hex(off) + " beyond the 64 KiB register BAR"), 0;
        if (off == kMmData) return indirect_read(regs_[kMmIndex / 4]);
        return reg_read(off);
    }

    void write(uint32_t off, uint32_t v) {
        if (off >= 0x10000 || off & 3) return fail("MMIO write at " + sqi::hex(off) + " beyond the 64 KiB register BAR");
        if (off == kMmData) return indirect_write(regs_[kMmIndex / 4], v);
        reg_mmio_write(off, v);
    }

private:
    static constexpr uint32_t kMmIndex = 0, kMmData = 4;

    uint32_t indirect_read(uint32_t index) {
        const uint32_t a = index & 0x7ffffffc;
        if (index >> 31) {
            if (const uint8_t* p = at(mc_base_ + a, 4)) return abi::rd_le32(p);
            return fail("MM_INDEX VRAM read at " + sqi::hex(a) + " outside VRAM"), 0;
        }
        if (a >= mm::kRegEnd) return fail("MM_INDEX register read at " + sqi::hex(a)), 0;
        return reg_read(a);
    }

    void indirect_write(uint32_t index, uint32_t v) {
        const uint32_t a = index & 0x7ffffffc;
        if (index >> 31) {
            if (uint8_t* p = at(mc_base_ + a, 4)) return abi::wr_le32(p, v);
            return fail("MM_INDEX VRAM write at " + sqi::hex(a) + " outside VRAM");
        }
        if (a >= mm::kRegEnd) return fail("MM_INDEX register write at " + sqi::hex(a));
        if (a < 0x10000) return reg_mmio_write(a, v);
        reg_write(a, v);
    }

    uint32_t reg_read(uint32_t off) {
        using namespace mm;
        const uint32_t fb_loc = static_cast<uint32_t>(mc_base_ >> 24 & 0xffff) |
                                static_cast<uint32_t>((mc_base_ + vram.size() - 1) >> 24 & 0xffff) << 16;
        switch (off) {
        case kR600McVmFbLocation: return r700() ? regs_[off / 4] : fb_loc;
        case kR700McVmFbLocation: return r700() ? fb_loc : regs_[off / 4];
        case kR600Ramcfg: return r700() ? regs_[off / 4] : ramcfg_;
        case kR700Ramcfg: return r700() ? ramcfg_ : regs_[off / 4];
        case kConfigMemsize: return static_cast<uint32_t>(vram.size());
        case kGrbmStatus: return 0; // the model runs each submission to its end: idle
        case kCpRbRptr: return rptr_;
        case kCpRbWptr: return wptr_;
        default: return regs_[off / 4];
        }
    }

    void reg_mmio_write(uint32_t off, uint32_t v) {
        using namespace mm;
        regs_[off / 4] = v;
        switch (off) {
        case kHdpMemCoherencyFlushCntl:
            if (!r700()) hdp_stale_ = false;
            break;
        case kHdpDebug1:
            if (r700()) hdp_stale_ = false;
            break;
        case kGrbmSoftReset:
            if (v & 1) me_init_ = false, rptr_ = wptr_ = 0, hung_ = false; // UNVERIFIED what a CP reset clears
            break;
        case kCpMeRamWaddr: me_addr_ = v; break;
        case kCpMeRamData: ucode(me_ram_, me_set_, me_addr_, v, "ME"); break;
        case kCpPfpUcodeAddr: pfp_addr_ = v; break;
        case kCpPfpUcodeData: ucode(pfp_ram_, pfp_set_, pfp_addr_, v, "PFP"); break;
        case kCpMeCntl:
            if (!(v & (kMeHalt | kPfpHalt))) {
                for (auto* set : {&me_set_, &pfp_set_})
                    if (std::find(set->begin(), set->end(), 0) != set->end())
                        fail("CP released before all " + std::to_string(set->size()) + " words of its " +
                             (set == &me_set_ ? "ME" : "PFP") + " microcode were written");
                run_ring();
            }
            break;
        case kCpRbRptrWr:
            if (!(regs_[kCpRbCntl / 4] & kRptrWrEna)) fail("CP_RB_RPTR_WR without RB_RPTR_WR_ENA");
            else rptr_ = v;
            break;
        case kCpRbWptr:
            ++count.kicks;
            wptr_ = v;
            run_ring();
            break;
        }
    }

    static constexpr uint32_t kMeHalt = 1u << 28, kPfpHalt = 1u << 26; // UNVERIFIED: linux r600d.h CP_ME_CNTL
    static constexpr uint32_t kRbNoUpdate = 1u << 27, kRptrWrEna = 1u << 31; // UNVERIFIED: linux r600d.h CP_RB_CNTL
    static constexpr uint64_t kLine = 64;
    static constexpr uint8_t kCbDirty = 1, kDbDirty = 2, kSoDirty = 4; // bits of the dirty_ masks
    static constexpr const char* kUnit[3] = {"CB", "DB", "stream out"};

    Chip chip_ = Chip::kRv670;
    uint64_t mc_base_ = 0;
    uint32_t ramcfg_ = 0;
    std::vector<uint32_t> regs_;
    std::vector<uint32_t> me_ram_, pfp_ram_;
    std::vector<uint8_t> me_set_, pfp_set_;
    uint32_t me_addr_ = 0, pfp_addr_ = 0;
    uint32_t rptr_ = 0, wptr_ = 0;
    bool me_init_ = false, hung_ = false;
    bool index_type_ = false, instances_ = false;
    uint32_t num_instances_ = 1;
    uint32_t base_pending_ = 0;        // RV6xx: surface bases written since their SURFACE_BASE_UPDATE
    uint32_t so_base_pending_ = 0;     // RS780-RV740: stream-out bases written since their STRMOUT_BASE_UPDATE
    uint32_t cp_base_[13] = {};        // the CP's copy of DB_DEPTH_BASE, CB_COLOR0-7_BASE, VGT_STRMOUT_BUFFER_BASE_0-3
    std::vector<uint64_t> dirty_[3];   // CB, DB, stream out: per 64 bytes of VRAM a mask of the bytes written, not flushed
    uint64_t dirty_lines_ = 0;
    bool unfenced_ = false, landing_ = false, hdp_stale_ = false; // landing: flushed, not yet behind a fence
    using Line = std::array<uint8_t, kLine>;
    std::unordered_map<uint64_t, Line> tc_, vc_, sh_; // lines the fetch caches hold, as they read them
    uint64_t cbuf_[3][16] = {};      // SQ_ALU_CONST_CACHE_PS/VS/GS_* in bytes, of the last stage()
    uint32_t cbuf_size_[3][16] = {}; // SQ_ALU_CONST_BUFFER_SIZE_PS/VS/GS_*
    std::unordered_map<uint64_t, Line> cbc_, dbc_;    // lines the CB and DB caches read
    std::vector<uint8_t> order_; // per line the micro tile order of the last tiled write: 1 CB displayable, 2 DB
    std::set<std::string> said_;      // errors reported in this packet
    uint64_t errors_ = 0;

    uint32_t& R(uint32_t addr) { return regs_[addr / 4]; }

    void fail(const std::string& s) {
        ++errors_;
        if (said_.insert(s).second && error) error(s);
    }

    bool needs_base_update() const { return chip_ != Chip::kR600 && !r700(); }

    uint8_t* at(uint64_t mc, uint64_t bytes) {
        if (mc < mc_base_ || mc - mc_base_ > vram.size() || bytes > vram.size() - (mc - mc_base_)) return nullptr;
        return vram.data() + (mc - mc_base_);
    }

    void ucode(std::vector<uint32_t>& ram, std::vector<uint8_t>& set, uint32_t& addr, uint32_t v, const char* what) {
        if (addr >= ram.size())
            return fail(std::string(what) + " microcode write beyond its " + std::to_string(ram.size()) +
                        " words (UNVERIFIED: linux radeon_ucode.h:27, r600.c:2670, rv770.c:1112)");
        ram[addr] = v, set[addr] = 1, ++addr;
    }

    // --- command processor ---

    bool running() const { return !(regs_[mm::kCpMeCntl / 4] & (kMeHalt | kPfpHalt)) && !hung_; }

    void run_ring() {
        using namespace mm;
        if (!running()) return;
        said_.clear();
        const uint32_t cntl = R(kCpRbCntl);
        const uint32_t bufsz = cntl & 0x3f;
        if (bufsz < 2 || bufsz > 22) return fail("CP_RB_CNTL RB_BUFSZ " + std::to_string(bufsz)), void(hung_ = true);
        const uint32_t words = 2u << bufsz; // UNVERIFIED: linux r600.c:2716 RB_BUFSZ = order_base_2(bytes / 8)
        if (cntl & 3u << 16) fail("CP_RB_CNTL BUF_SWAP is not modelled");
        const uint64_t base = uint64_t{R(kCpRbBase)} << 8;
        if (!at(base, uint64_t{words} * 4)) return fail("ring at " + sqi::hex(base) + " outside VRAM"), void(hung_ = true);
        if (wptr_ >= words || rptr_ >= words) return fail("ring pointer beyond the ring size"), void(hung_ = true);
        std::vector<uint32_t> body;
        while (rptr_ != wptr_ && !hung_) {
            const uint32_t avail = (wptr_ - rptr_) & (words - 1);
            const uint32_t h = ring_word(base, rptr_);
            const uint32_t type = h >> 30;
            const uint32_t n = type == 2 ? 1 : ((h >> 16) & 0x3fff) + 2;
            if (n > avail) {
                fail("PM4 packet " + sqi::hex(h) + " of " + std::to_string(n) + " words crosses WPTR");
                hung_ = true;
                break;
            }
            body.resize(n - 1);
            for (uint32_t i = 1; i < n; ++i) body[i - 1] = ring_word(base, (rptr_ + i) & (words - 1));
            rptr_ = (rptr_ + n) & (words - 1);
            ++count.packets;
            said_.clear();
            if (type == 3) packet3(h, body);
            else if (type != 2) fail("PM4 type-" + std::to_string(type) + " packet " + sqi::hex(h));
        }
        if (!(cntl & kRbNoUpdate)) {
            const uint64_t wb = (R(kCpRbRptrAddr) & ~3u) | uint64_t{R(kCpRbRptrAddrHi) & 0xff} << 32;
            if (uint8_t* p = at(wb, 4)) abi::wr_le32(p, rptr_);
            else fail("CP_RB_RPTR_ADDR " + sqi::hex(wb) + " outside VRAM");
        }
    }

    uint32_t ring_word(uint64_t base, uint32_t i) { return abi::rd_le32(at(base + uint64_t{i} * 4, 4)); }

    void packet3(uint32_t h, const std::vector<uint32_t>& b) {
        const uint32_t op = h >> 8 & 0xff;
        if (h & 1) return fail("PM4 PREDICATE is not modelled");
        auto need = [&](size_t n, const char* name) {
            if (b.size() == n) return true;
            fail(std::string(name) + " with " + std::to_string(b.size()) + " words, needs " + std::to_string(n));
            return false;
        };
        if (op != 0x44 && !me_init_) return fail("PM4 opcode " + sqi::hex(op) + " before ME_INITIALIZE");
        switch (op) {
        case 0x44: // ME_INITIALIZE; UNVERIFIED: linux r600.c:2686 r600_cp_start
            if (need(6, "ME_INITIALIZE")) me_init_ = true;
            break;
        case 0x28: need(2, "CONTEXT_CONTROL"); break; // UNVERIFIED: linux r600.c:2330
        case 0x68: set_regs("SET_CONFIG_REG", 0x8000, 0xac00, b); break; // ranges UNVERIFIED: linux r600d.h:1687
        case 0x69: set_regs("SET_CONTEXT_REG", 0x28000, 0x29000, b); break;
        case 0x6a: set_regs("SET_ALU_CONST", mm::kAluConst, 0x32000, b); break;
        case 0x6b: set_regs("SET_BOOL_CONST", mm::kBoolConst, mm::kRegEnd, b); break;
        case 0x6c: set_regs("SET_LOOP_CONST", mm::kLoopConst, mm::kBoolConst, b); break;
        case 0x6d: set_regs("SET_RESOURCE", mm::kResource, mm::kSampler, b); break;
        case 0x6e: set_regs("SET_SAMPLER", mm::kSampler, mm::kCtlConst, b); break;
        case 0x6f: set_regs("SET_CTL_CONST", mm::kCtlConst, mm::kLoopConst, b); break;
        case 0x43:
            if (need(4, "SURFACE_SYNC")) surface_sync(b[0], b[1], b[2]);
            break;
        case 0x46:
            if (!b.empty() && need((b[0] & 0x3f) == 21 || (b[0] & 0x3f) == 32 ? 3 : 1, "EVENT_WRITE")) {
                if ((b[0] & 0x3f) == 32) so_stats(b);
                else if ((b[0] & 0x3f) == 21) zpass_done(b);
                else event(b[0] & 0x3f, false);
            }
            break;
        case 0x47:
            if (need(5, "EVENT_WRITE_EOP")) event_eop(b);
            break;
        case 0x2a:
            if (need(1, "INDEX_TYPE")) R(mm::kVgtIndexType) = b[0] & 3, index_swap_ = b[0] >> 2 & 3, index_type_ = true;
            break;
        case 0x2f:
            if (need(1, "NUM_INSTANCES")) num_instances_ = b[0] ? b[0] : 1, instances_ = true;
            break;
        case 0x2d:
            if (need(2, "DRAW_INDEX_AUTO")) draw_auto(b[0], b[1]);
            break;
        case 0x2b:
            if (need(4, "DRAW_INDEX")) draw_index(b);
            break;
        case 0x2e:
            if (b.size() < 2) fail("DRAW_INDEX_IMMD without INDEX_COUNT and DRAW_INITIATOR");
            else draw_index_immd(b);
            break;
        case 0x73:
            if (need(1, "SURFACE_BASE_UPDATE")) base_update(b[0]);
            break;
        case 0x34: // UNVERIFIED: linux r600d.h:1607
            if (need(5, "STRMOUT_BUFFER_UPDATE")) so_buffer_update(b);
            break;
        case 0x72: // UNVERIFIED: linux r600d.h:1710, R7xx (Mesa r600_streamout.c:176 also RS780/RS880)
            if (!need(2, "STRMOUT_BASE_UPDATE")) break;
            if (!so_base_update()) fail("STRMOUT_BASE_UPDATE before RS780");
            if (b[0] > 3 || b[1] != R(mm::kVgtStrmoutBufferSize0 + b[0] * 16 + 8))
                fail("STRMOUT_BASE_UPDATE of another base than VGT_STRMOUT_BUFFER_BASE_" + std::to_string(b[0] & 3));
            else so_base_pending_ &= ~(1u << b[0]);
            break;
        case 0x3c:
            if (need(6, "WAIT_REG_MEM")) wait_reg_mem(b);
            break;
        default: fail("PM4 type-3 opcode " + sqi::hex(op) + " is not modelled"); break;
        }
    }

    void set_regs(const char* name, uint32_t base, uint32_t end, const std::vector<uint32_t>& b) {
        if (b.size() < 2) return fail(std::string(name) + " without data");
        const uint32_t addr = base + (b[0] & 0xffff) * 4;
        if (b[0] >> 16 || addr + (b.size() - 1) * 4 > end)
            return fail(std::string(name) + " at " + sqi::hex(addr) + " for " + std::to_string(b.size() - 1) +
                        " registers leaves its range up to " + sqi::hex(end));
        for (size_t i = 1; i < b.size(); ++i) reg_write(addr + static_cast<uint32_t>(i - 1) * 4, b[i]);
    }

    bool drawn_ = false; // a draw since the last WAIT_UNTIL WAIT_3D_IDLE
    bool rings_changed_ = false; // GS ring registers written since the last VGT_FLUSH
    bool vgt_flushed_ = true;    // a VGT_FLUSH since the last draw

    void reg_write(uint32_t addr, uint32_t v) {
        using namespace mm;
        // "All ES, VS, and GS work (and PS work for R600) must be flushed before writing this register" (R6xx
        // registers SQ_GPR_RESOURCE_MGMT_1/2, SQ_STACK_RESOURCE_MGMT_1/2)
        if (drawn_ && (addr == kSqGprResourceMgmt1 || addr == kSqGprResourceMgmt2 || addr == kSqStackResourceMgmt1 ||
                       addr == kSqStackResourceMgmt2) && regs_[addr / 4] != v)
            fail(sqi::hex(addr) + " changed after a draw without WAIT_UNTIL WAIT_3D_IDLE (all work flushed first)");
        // the VGT flushed before and after ring changes (UNVERIFIED: Mesa r600_state.c:2003)
        if (addr >= kSqEsgsRingBase && addr <= kSqGsvsRingSize && regs_[addr / 4] != v) {
            if (drawn_) fail(sqi::hex(addr) + " (GS ring) changed after a draw without WAIT_UNTIL WAIT_3D_IDLE");
            if (!vgt_flushed_) fail(sqi::hex(addr) + " (GS ring) changed after a draw without a VGT_FLUSH event");
            rings_changed_ = true;
        }
        if (addr == kWaitUntil && v >> 15 & 1) drawn_ = false;
        regs_[addr / 4] = v;
        const bool so_base = addr >= kVgtStrmoutBufferSize0 && addr < kVgtStrmoutBufferSize0 + 64 && (addr & 15) == 8;
        if (addr == kDbDepthBase || (addr >= kCbColor0Base && addr < kCbColor0Base + 32) || so_base) {
            const uint32_t bit = addr == kDbDepthBase ? 0 : so_base ? 9 + (addr - kVgtStrmoutBufferSize0) / 16 : 1 + (addr - kCbColor0Base) / 4;
            if (needs_base_update()) base_pending_ |= 1u << bit;
            else cp_base_[bit] = v;
            if (so_base && so_base_update()) so_base_pending_ |= 1u << (bit - 9);
        } else if (addr >= kScratchReg0 && addr < kScratchReg0 + 32) {
            // UNVERIFIED: linux r600.c:2716 scratch write-back of CP writes to SCRATCH_ADDR when SCRATCH_UMSK allows
            const uint32_t i = (addr - kScratchReg0) / 4;
            if (R(kScratchUmsk) >> i & 1) {
                const uint64_t wb = (uint64_t{R(kScratchAddr)} << 8) + i * 4;
                if (uint8_t* p = at(wb, 4)) abi::wr_le32(p, v);
                else fail("SCRATCH_ADDR " + sqi::hex(wb) + " outside VRAM");
            }
        }
    }

    // Surface base register i: DB_DEPTH_BASE, CB_COLOR0-7_BASE, VGT_STRMOUT_BUFFER_BASE_0-3
    static uint32_t base_reg(uint32_t i) {
        return i == 0 ? mm::kDbDepthBase : i < 9 ? mm::kCbColor0Base + (i - 1) * 4 : mm::kVgtStrmoutBufferSize0 + (i - 9) * 16 + 8;
    }
    static std::string base_name(uint32_t i) {
        return i == 0 ? "DB_DEPTH_BASE" : i < 9 ? "CB_COLOR" + std::to_string(i - 1) + "_BASE" : "VGT_STRMOUT_BUFFER_BASE_" + std::to_string(i - 9);
    }

    // SURFACE_BASE_UPDATE bit 0 DB_DEPTH_BASE, bits 1-8 CB_COLOR0-7_BASE, 9-12 VGT_STRMOUT_BUFFER_BASE_0-3 (3D guide 5.3.3.9)
    void base_update(uint32_t bits) {
        if (!needs_base_update()) return;
        if (bits >> 13) fail("SURFACE_BASE_UPDATE COHER_BASE0/1: COHER_DEST_BASE is not modelled");
        for (uint32_t i = 0; i < 13; ++i)
            if (bits >> i & 1) cp_base_[i] = regs_[base_reg(i) / 4];
        base_pending_ &= ~bits;
    }

    void check_base_updates(const char* at_what) {
        for (uint32_t i = 0; i < 13; ++i)
            if (base_pending_ >> i & 1)
                fail(base_name(i) + " written without SURFACE_BASE_UPDATE before " + at_what + " (RV6xx, 3D guide 5.3.3.9)");
        base_pending_ = 0;
    }

    // UNVERIFIED: RS780 to RV740 lock up without STRMOUT_BASE_UPDATE after VGT_STRMOUT_BUFFER_BASE (Mesa r600_streamout.c:176)
    bool so_base_update() const { return chip_ >= Chip::kRs780; }

    // --- coherency ---

    // CP_COHER_CNTL bits UNVERIFIED: linux r600d.h CP_COHER_CNTL. The destination actions only happen when no
    // destination base is enabled or an enabled one lies in the range (3D guide 3.1.1).
    void surface_sync(uint32_t cntl, uint32_t size, uint32_t base) {
        ++count.syncs;
        check_base_updates("SURFACE_SYNC");
        const uint64_t lo = uint64_t{base} << 8;
        const uint64_t hi = size == 0xffffffffu ? ~uint64_t{0} : lo + (uint64_t{size} << 8);
        if (cntl & 3) fail("CP_COHER_CNTL COHER_DEST_BASE compares are not modelled");
        // SO0-3_DEST_BASE_ENA 2-5, CB0-7 6-13, DB 14
        bool dest = !(cntl & 0x7ffc);
        for (uint32_t i = 0; i < 13; ++i) {
            const uint32_t bit = i == 0 ? 14 : i < 9 ? 6 + (i - 1) : 2 + (i - 9);
            const uint64_t at = uint64_t{cp_base_[i]} << 8;
            if (cntl >> bit & 1 && at >= lo && at < hi) dest = true;
        }
        const bool vc = R(mm::kSqConfig) & 1;
        // UNVERIFIED: CB_ACTION and DB_ACTION flush and invalidate (3D guide 3.1.1 "flush and invalidate caches")
        if (dest && cntl & 1u << 25) flush(kCbDirty, lo, hi), invalidate(cbc_, lo, hi);
        if (dest && cntl & 1u << 26) flush(kDbDirty, lo, hi), invalidate(dbc_, lo, hi);
        // UNVERIFIED: SMX_ACTION writes stream-out data back (Mesa r600_hw_context.c:201 with the SO dest bases)
        if (dest && cntl & 1u << 28) flush(kSoDirty, lo, hi);
        if (cntl & 1u << 23 || (!vc && cntl & 1u << 24)) invalidate(tc_, lo, hi);
        if (vc && cntl & 1u << 24) invalidate(vc_, lo, hi);
        if (cntl & 1u << 27) invalidate(sh_, lo, hi);
    }

    // The whole 64 bytes of a line in the range: CB and DB caches write back at least this granularity (UNVERIFIED)
    void flush(uint8_t what, uint64_t lo, uint64_t hi) {
        const uint64_t lines = dirty_[0].size();
        const uint64_t first = lo <= mc_base_ ? 0 : (lo - mc_base_) / kLine;
        const uint64_t last = hi < mc_base_ || hi - mc_base_ > vram.size() ? lines : (hi - mc_base_ + kLine - 1) / kLine;
        for (uint64_t i = first; i < last && i < lines; ++i) {
            const bool was = dirty_[0][i] || dirty_[1][i] || dirty_[2][i];
            for (uint32_t k = 0; k < 3; ++k)
                if (what >> k & 1 && dirty_[k][i]) dirty_[k][i] = 0, unfenced_ = landing_ = true;
            if (was && !dirty_[0][i] && !dirty_[1][i] && !dirty_[2][i]) --dirty_lines_;
        }
    }

    static void invalidate(std::unordered_map<uint64_t, Line>& c, uint64_t lo, uint64_t hi) {
        if (!lo && hi == ~uint64_t{0}) return c.clear();
        for (auto it = c.begin(); it != c.end();)
            it = it->first * kLine + kLine > lo && it->first * kLine < hi ? c.erase(it) : std::next(it);
    }

    // Events of VGT_EVENT_INITIATOR: CACHE_FLUSH(_AND_INV) and their TS forms flush the CB and DB
    void event(uint32_t ev, bool eop) {
        const bool flushes = ev == 4 || ev == 20 || (!eop && (ev == 6 || ev == 22));
        if (!eop && ev == 36) { // VGT_FLUSH
            rings_changed_ = false, vgt_flushed_ = true;
            return;
        }
        if (!eop && ev == 31) { // SO_VGTSTREAMOUT_FLUSH: the VGT updates the offsets, the CP reads them
            so_stale_ = false;
            R(mm::kCpStrmoutCntl) |= 1; // OFFSET_UPDATE_DONE, UNVERIFIED: Mesa r600_streamout.c:151
            return;
        }
        if (eop ? !flushes : !(flushes || ev == 15 || ev == 16))
            return fail("event " + std::to_string(ev) + (eop ? " in EVENT_WRITE_EOP" : " in EVENT_WRITE") + " is not modelled");
        if (flushes) flush(kCbDirty | kDbDirty, 0, ~uint64_t{0});
        if (ev == 20 || ev == 22) cbc_.clear(), dbc_.clear(); // CACHE_FLUSH_AND_INV(_TS): 3D guide, EVENT_WRITE_EOP
    }

    // WAIT_REG_MEM (3D guide 4.3; fields UNVERIFIED: linux r600d.h:1615): only register polls of CP_STRMOUT_CNTL,
    // which must already hold, since the model runs every unit in order
    void wait_reg_mem(const std::vector<uint32_t>& b) {
        const uint32_t fn = b[0] & 7, reg = b[1] << 2, ref = b[3], mask = b[4];
        if (b[0] & 0x10 || reg != mm::kCpStrmoutCntl || fn != 3)
            return fail("WAIT_REG_MEM other than a register equal test of CP_STRMOUT_CNTL is not modelled");
        if ((R(reg) & mask) != ref) fail("WAIT_REG_MEM on CP_STRMOUT_CNTL never ends: no SO_VGTSTREAMOUT_FLUSH since it was cleared");
    }

    // SAMPLE_STREAMOUTSTATS (R6xx registers VGT_EVENT_INITIATOR 32): the counters of stream 0 to memory. UNVERIFIED
    // layout: PrimitiveStorageNeeded, then NumPrimitivesWritten, 64 bits each with bit 63 set (Mesa r600_query.c:1190)
    void so_stats(const std::vector<uint32_t>& b) {
        if ((b[0] >> 8 & 0xf) != 3) fail("SAMPLE_STREAMOUTSTATS without EVENT_INDEX 3");
        const uint64_t a = b[1] | uint64_t{b[2] & 0xff} << 32;
        uint8_t* p = (a & 7) ? nullptr : at(a, 16);
        if (!p) return fail("SAMPLE_STREAMOUTSTATS address " + sqi::hex(a));
        const uint64_t v[2] = {so_needed_ | uint64_t{1} << 63, so_written_ | uint64_t{1} << 63};
        for (int i = 0; i < 2; ++i) abi::wr_le32(p + 8 * i, static_cast<uint32_t>(v[i])), abi::wr_le32(p + 8 * i + 4, static_cast<uint32_t>(v[i] >> 32));
        unfenced_ = landing_ = true;
    }

    // ZPASS_DONE (R6xx registers VGT_EVENT_INITIATOR, 3D guide EVENT_WRITE: quadword address): every enabled render
    // backend writes its count. UNVERIFIED layout: 64 bits at 16 bytes per backend, bit 63 set (Mesa r600_query.c:1164)
    void zpass_done(const std::vector<uint32_t>& b) {
        const uint64_t a = b[1] | uint64_t{b[2] & 0xff} << 32;
        if (a & 7) return fail("ZPASS_DONE address " + sqi::hex(a) + " not quadword aligned");
        if (zpass_seen_ && zpass_inexact_) fail(std::string("ZPASS_DONE after draws counting ") + zpass_inexact_);
        zpass_seen_ = true, zpass_inexact_ = nullptr;
        const uint32_t off = R(mm::kCcRbBackendDisable) >> 16 & 0xff;
        for (uint32_t rb = 0; rb < 8; ++rb) {
            if (off >> rb & 1) continue;
            uint8_t* p = at(a + 16 * rb, 8);
            if (!p) return fail("ZPASS_DONE address " + sqi::hex(a + 16 * rb) + " outside VRAM");
            const uint64_t v = zpass_[rb] | uint64_t{1} << 63;
            abi::wr_le32(p, static_cast<uint32_t>(v)), abi::wr_le32(p + 4, static_cast<uint32_t>(v >> 32));
        }
        unfenced_ = landing_ = true;
    }

    // The render backend of a pixel: its tile pipe through GB_TILING_CONFIG BACKEND_MAP (UNVERIFIED: linux r600.c:1934
    // r6xx_remap_render_backend, 2 bits per pipe). UNVERIFIED pipe: one row of 8x8 tiles per pipe, as the macro tile
    // is 8 * pipes rows high
    uint32_t backend_of(int32_t y) {
        const uint32_t gb = R(mm::kGbTilingConfig), pipes = 1u << (gb >> 1 & 3);
        const uint32_t pipe = static_cast<uint32_t>(y >> 3) % pipes, rb = gb >> (16 + 2 * pipe) & 3;
        if (R(mm::kCcRbBackendDisable) >> (16 + rb) & 1)
            fail("GB_TILING_CONFIG BACKEND_MAP sends tile pipe " + std::to_string(pipe) + " to disabled render backend " + std::to_string(rb));
        return rb;
    }

    void event_eop(const std::vector<uint32_t>& b) {
        event(b[0] & 0x3f, true);
        const uint32_t sel = b[2] >> 29;
        const uint64_t addr = b[1] | uint64_t{b[2] & 0xff} << 32;
        ++count.fences;
        if (sel == 0) return;
        if (sel > 2 || addr & (sel == 1 ? 3 : 7)) return fail("EVENT_WRITE_EOP DATA_SEL " + std::to_string(sel) + " at " + sqi::hex(addr));
        uint8_t* p = at(addr, sel * 4);
        if (!p) return fail("EVENT_WRITE_EOP address " + sqi::hex(addr) + " outside VRAM");
        abi::wr_le32(p, b[3]);
        if (sel == 2) abi::wr_le32(p + 4, b[4]);
        // the CPU learns of the flushed data from this fence; its HDP read path is flushed after it (3D guide 4.5.1.2)
        if (landing_) hdp_stale_ = true;
        unfenced_ = landing_ = false;
    }

    // Every shader core read: no unflushed CB/DB output, no line that changed since its cache read it
    void shader_read(Mem::Kind k, uint64_t addr, uint64_t bytes) {
        if (!bytes || addr < mc_base_ || addr - mc_base_ + bytes > vram.size()) return; // a fault, sq.h reports it
        const bool vc = R(mm::kSqConfig) & 1;
        // UNVERIFIED: kcache constants through the shader cache, as instructions (Mesa r600_hw_context.c:150)
        const bool sh = k == Mem::kInstruction || k == Mem::kConstant;
        auto& cache = sh ? sh_ : k == Mem::kVertex && vc ? vc_ : tc_;
        const char* name = sh ? "SH" : k == Mem::kVertex && vc ? "VC" : "TC";
        cache_read(cache, name, -1, addr, bytes);
        // UNVERIFIED: the CB has no tile type and writes the displayable order, the DB the non-displayable one
        // (CB_COLOR*_INFO has no such field; mesa r600_texture.c:974 non_disp_tiling for depth only)
        if (k == Mem::kTextureDisp || k == Mem::kTextureNonDisp) {
            const uint8_t bad = k == Mem::kTextureDisp ? 2 : 1;
            for (uint64_t l = (addr - mc_base_) / kLine; l * kLine < addr - mc_base_ + bytes; ++l)
                if (order_[l] == bad)
                    fail(std::string("TILE_TYPE ") + (bad == 2 ? "0 texture read of a surface the DB wrote in the non-displayable" :
                         "1 texture read of a surface the CB wrote in the displayable") + " micro tile order at " +
                         sqi::hex(mc_base_ + l * kLine));
        }
    }

    // A read through a cache: no unflushed bytes of another writer, no used bytes changed since the cache read the
    // line; self: the unit reading (0 CB, 1 DB), -1 for the fetch caches
    void cache_read(std::unordered_map<uint64_t, Line>& cache, const char* name, int self, uint64_t addr, uint64_t bytes) {
        const uint64_t a = addr - mc_base_;
        for (uint64_t l = a / kLine; l * kLine < a + bytes; ++l) {
            const uint64_t from = std::max(a, l * kLine) - l * kLine, to = std::min(a + bytes, (l + 1) * kLine) - l * kLine;
            const uint64_t used = (to - from == 64 ? ~uint64_t{0} : ((uint64_t{1} << (to - from)) - 1)) << from;
            for (int u = 0; u < 3; ++u)
                if (u != self && dirty_[u][l] & used)
                    fail(std::string(name) + " read of " + sqi::hex(mc_base_ + l * kLine) + " that the " + kUnit[u] +
                         " wrote, without a SURFACE_SYNC or cache flush event flushing it");
            const uint8_t* now = vram.data() + l * kLine;
            auto [it, fresh] = cache.try_emplace(l);
            if (fresh) {
                std::copy(now, now + kLine, it->second.begin());
            } else if (!std::equal(now + from, now + to, it->second.begin() + from)) {
                fail(std::string(name) + " line at " + sqi::hex(mc_base_ + l * kLine) +
                     " changed since the cache read it, without invalidating the " + name + " cache");
                std::copy(now, now + kLine, it->second.begin());
            }
        }
    }

    // A CB (0) or DB (1) write of one element: dirty until flushed; a line the cache holds keeps its new bytes
    void cache_wrote(int self, uint64_t mc, uint32_t bytes, uint8_t order) {
        mark(mc, bytes, self ? kDbDirty : kCbDirty);
        auto& cache = self ? dbc_ : cbc_;
        const uint64_t a = mc - mc_base_;
        for (uint64_t l = a / kLine; l * kLine < a + bytes; ++l) {
            order_[l] = order;
            if (auto it = cache.find(l); it != cache.end())
                std::copy(vram.data() + l * kLine, vram.data() + (l + 1) * kLine, it->second.begin());
        }
    }

    void mark(uint64_t mc, uint32_t bytes, uint8_t what) {
        const uint32_t k = what == kSoDirty ? 2 : what == kDbDirty;
        const uint64_t a = mc - mc_base_;
        for (uint64_t l = a / kLine; l * kLine < a + bytes; ++l) {
            const uint64_t from = std::max(a, l * kLine) - l * kLine, to = std::min(a + bytes, (l + 1) * kLine) - l * kLine;
            if (!dirty_[0][l] && !dirty_[1][l] && !dirty_[2][l]) ++dirty_lines_;
            dirty_[k][l] |= (to - from == 64 ? ~uint64_t{0} : ((uint64_t{1} << (to - from)) - 1)) << from;
        }
    }

    // GB_TILING_CONFIG; its copies must match (RV630 RRG DCP_TILING_CONFIG)
    Tiling tiling() {
        using namespace mm;
        const uint32_t gb = R(kGbTilingConfig);
        if ((gb >> 4 & 3) > 1 || (gb >> 6 & 3) > 1) fail("GB_TILING_CONFIG BANK_TILING or GROUP_SIZE has a reserved value");
        if ((R(kDcpTilingConfig) & 0xffff) != (gb & 0xffff) || (R(kHdpTilingConfig) & 0xffff) != (gb & 0xffff))
            fail("DCP_TILING_CONFIG or HDP_TILING_CONFIG differs from GB_TILING_CONFIG (RV630 RRG: all copies must match)");
        return tiling_config(gb);
    }

    // --- draw ---

    struct Vtx {
        float pos[4] = {};
        uint32_t param[32][4] = {};
        uint32_t params = 0; // mask of exported parameters
        bool has_pos = false;
        float misc[4] = {}, cc[8] = {}; // VS_OUT_MISC_VEC, VS_OUT_CCDIST0/1
        uint8_t pos_got = 0;            // ClipState::slot kinds the VS exported
        std::vector<std::array<uint32_t, 3>> so; // MEM_STREAM writes: buffer, dword, value
    };

    // The hardware stages; the ES takes the VS constants, resources and samplers (UNVERIFIED: the R6xx registers
    // have no ES sets; Mesa r600 binds the VS stage's whether the VS runs as ES or not)
    enum Hw : uint32_t { kHwPs, kHwVs, kHwGs, kHwEs };
    static constexpr const char* kHwName[4] = {"PS", "VS", "GS", "ES"};

    Stage stage(bool pixel) { return stage(pixel ? kHwPs : kHwVs); }
    Stage stage(Hw hw) {
        using namespace mm;
        static constexpr uint32_t kStart[4] = {kSqPgmStartPs, kSqPgmStartVs, kSqPgmStartGs, kSqPgmStartEs},
                                  kRes[4] = {kSqPgmResourcesPs, kSqPgmResourcesVs, kSqPgmResourcesGs, kSqPgmResourcesEs},
                                  kCf[4] = {kSqPgmCfOffsetPs, kSqPgmCfOffsetVs, kSqPgmCfOffsetGs, kSqPgmCfOffsetEs};
        const bool pixel = hw == kHwPs, gs = hw == kHwGs;
        const uint32_t set = pixel ? 0u : gs ? 2u : 1u; // PS, VS, GS sets
        Stage s;
        s.family = r700() ? Family::kR700 : Family::kR600;
        s.pixel = pixel, s.gs = gs, s.es = hw == kHwEs;
        s.wave = chip_info(chip_).wave;
        const uint32_t res = R(kRes[hw]), sq = R(kSqConfig);
        s.start = (uint64_t{R(kStart[hw])} << 8) + (uint64_t{R(kCf[hw]) & 0xfffff} << 3);
        s.fetch_start = uint64_t{R(kSqPgmStartFs)} << 8;
        s.gprs = res & 0xff, s.stack = res >> 8 & 0xff;
        s.clause_temps = R(kSqGprResourceMgmt1) >> 28;
        s.dx9_consts = sq >> 2 & 1, s.alu_prefer_vector = sq >> 3 & 1;
        s.cube_wrap = !(R(kTaCntlAux) & 1);
        s.dx10_clamp = chip_ == Chip::kR600 ? sq >> 4 & 1 : res >> 21 & 1; // SQ_CONFIG: R600 only
        s.tiling = tiling();
        s.cfile = &regs_[(kAluConst + set * 256 * 16) / 4]; // UNVERIFIED for the GS: 256 constants per stage
        static constexpr uint32_t kCache[3] = {kSqAluConstCachePs, kSqAluConstCacheVs, kSqAluConstCacheGs},
                                  kSize[3] = {kSqAluConstBufferSizePs, kSqAluConstBufferSizeVs, kSqAluConstBufferSizeGs};
        for (uint32_t i = 0; i < 16; ++i) {
            cbuf_[set][i] = uint64_t{R(kCache[set] + i * 4)} << 8;
            cbuf_size_[set][i] = R(kSize[set] + i * 4) & 0x1ff;
        }
        s.cbuf = cbuf_[set], s.cbuf_size = cbuf_size_[set];
        // UNVERIFIED stage bases: mesa r600d.h:3823 (resources PS 0, VS 160, GS 336), samplers PS 0, VS 18, GS 36
        static constexpr uint32_t kResBase[3] = {0, 160, 336}, kSampBase[3] = {0, 18, 36},
                                  kBorder[3] = {kTdPsBorder, kTdVsBorder, kTdGsBorder};
        s.res = &regs_[(kResource + kResBase[set] * 28) / 4], s.nres = 160;
        s.fetch_res = s.res, s.nfetch_res = s.nres;
        s.samp = &regs_[(kSampler + kSampBase[set] * 12) / 4], s.nsamp = 18;
        s.border = &regs_[kBorder[set] / 4];
        s.loop_const = &regs_[(kLoopConst + set * 32 * 4) / 4];
        s.bool_const = regs_[(kBoolConst + set * 4) / 4];
        s.base_vtx = R(kCtlConst), s.start_inst = R(kCtlConst + 4);
        s.size_faults = true;
        s.ms_compressed = [this](uint64_t b) { return ms_compressed_.count(b) != 0; };
        s.mem.at = [this](uint64_t a, uint64_t n) { return at(a, n); };
        s.mem.read = [this](Mem::Kind k, uint64_t a, uint64_t n, bool helper) {
            if (!helper) shader_read(k, a, n);
        };
        const std::string name = kHwName[hw];
        s.error = [this, name](const std::string& e) { fail(name + ": " + e); };
        const uint32_t pool = R(hw < kHwGs ? kSqGprResourceMgmt1 : kSqGprResourceMgmt2) >> (hw & 1 ? 16 : 0) & 0xff;
        if (s.gprs > pool)
            fail(name + " NUM_GPRS " + std::to_string(s.gprs) + " exceeds SQ_GPR_RESOURCE_MGMT_" + (hw < kHwGs ? "1 " : "2 ") +
                 std::to_string(pool));
        const uint32_t stack = R(hw < kHwGs ? kSqStackResourceMgmt1 : kSqStackResourceMgmt2) >> (hw & 1 ? 16 : 0) & 0xfff;
        if (s.stack > stack)
            fail(name + " STACK_SIZE " + std::to_string(s.stack) + " exceeds SQ_STACK_RESOURCE_MGMT_" +
                 (hw < kHwGs ? "1 " : "2 ") + std::to_string(stack));
        if (pixel && res >> 31 & 1) fail("SQ_PGM_RESOURCES_PS CLAMP_CONSTS is not modelled");
        if (pixel && chip_ == Chip::kR600 && !(res >> 28 & 1))
            fail("SQ_PGM_RESOURCES_PS UNCACHED_FIRST_INST must be set on the R600 (R6xx registers)");
        return s;
    }

    void draw_auto(uint32_t n, uint32_t init) {
        if (!draw_start(init, 2, "DRAW_INDEX_AUTO")) return;
        std::vector<uint32_t> idx(n);
        for (uint32_t i = 0; i < n; ++i) idx[i] = i;
        draw_prims(idx, false);
    }

    // ids: vertex indices after VGT_INDX_OFFSET and the VGT_MIN/MAX_VTX_INDX clamp
    void run_vs(std::vector<Vtx>& v, uint32_t inst, const std::vector<uint32_t>& ids, const uint32_t* pid = nullptr) {
        using namespace mm;
        Stage s = stage(false);
        const uint32_t exports = (R(kSpiVsOutConfig) >> 1 & 31) + 1;
        if (R(kSpiVsOutConfig) & 1) fail("SPI_VS_OUT_CONFIG VS_PER_COMPONENT is not modelled");
        const uint32_t wave = chip_info(chip_).wave;
        Lanes l;
        for (uint32_t first = 0; first < v.size(); first += wave) {
            const uint32_t n = std::min<uint32_t>(wave, static_cast<uint32_t>(v.size()) - first);
            l.resize(n);
            for (uint32_t i = 0; i < n; ++i) {
                l.reg(i, 0)[0] = ids[first + i]; // 3D guide 2.5.3: R0 holds the vertex ID
                l.reg(i, 0)[3] = inst; // UNVERIFIED: mesa sfn_shader_vs.cpp:520 instance ID in R0.w
                if (pid) l.reg(i, 0)[2] = pid[first + i];
            }
            s.exp = [&](uint32_t type, uint32_t base, uint32_t lane, const uint32_t c[4], uint32_t mask) {
                Vtx& x = v[first + lane];
                if (mask != 0xf && !(type == 1 && base > 60)) fail("VS export with a component mask");
                if (type == 1 && base == 60) {
                    for (int k = 0; k < 4; ++k) x.pos[k] = sqi::uf(c[k]);
                    x.has_pos = true;
                } else if (type == 1 && base > 60 && base < 64) {
                    pos_export(x, base - 60, c, mask);
                } else if (type == 2) {
                    if (base >= exports) fail("VS exports parameter " + std::to_string(base) + " beyond VS_EXPORT_COUNT");
                    std::copy(c, c + 4, x.param[base]);
                    x.params |= 1u << base;
                } else if (type == 0) {
                    fail("VS pixel export");
                }
            };
            s.stream = [&](uint32_t buffer, uint32_t dword, uint32_t lane, uint32_t value) {
                v[first + lane].so.push_back({buffer, dword, value});
            };
            run(s, l);
        }
        for (const Vtx& x : v)
            if (!x.has_pos) return fail("VS without a position export");
    }

    // Scissors (R6xx registers PA_SC_*_SCISSOR): [x0, x1) x [y0, y1)
    struct Rect {
        int32_t x0 = 0, y0 = 0, x1 = 8192, y1 = 8192;
        void cut(int32_t a, int32_t b, int32_t c, int32_t d) { x0 = std::max(x0, a), y0 = std::max(y0, b), x1 = std::min(x1, c), y1 = std::min(y1, d); }
    };

    static int32_t sext(uint32_t v, unsigned bits) { return static_cast<int32_t>(v << (32 - bits)) >> (32 - bits); }

    Rect scissor() {
        using namespace mm;
        const uint32_t wo = R(kWindowOffset);
        const int32_t ox = sext(wo & 0x7fff, 15), oy = sext(wo >> 16 & 0x7fff, 15);
        Rect r;
        auto offset_rect = [&](uint32_t tl, uint32_t br) {
            const int32_t dx = tl >> 31 ? 0 : ox, dy = tl >> 31 ? 0 : oy;
            r.cut((tl & 0x3fff) + dx, (tl >> 16 & 0x3fff) + dy, (br & 0x3fff) + dx, (br >> 16 & 0x3fff) + dy);
        };
        offset_rect(R(kWindowScissorTl), R(kWindowScissorBr));
        offset_rect(R(kGenericScissorTl), R(kGenericScissorBr));
        // UNVERIFIED: the viewport scissor 0 always applies (mesa r600_state.c programs it for every draw)
        offset_rect(R(kVportScissor0Tl), R(kVportScissor0Br));
        const uint32_t stl = R(kScreenScissorTl), sbr = R(kScreenScissorBr);
        r.cut(std::max(0, sext(stl & 0x7fff, 15)), std::max(0, sext(stl >> 16 & 0x7fff, 15)),
              std::max(0, sext(sbr & 0x7fff, 15)), std::max(0, sext(sbr >> 16 & 0x7fff, 15)));
        return r;
    }

    // Float to the fixed-point grid of PA_SU_VTX_CNTL, in 1/256 pixel
    static int64_t quantize(double v, uint32_t vtx) {
        static const int32_t kSteps[8] = {16, 8, 4, 2, 1, 256, 256, 256};
        const int32_t steps = kSteps[vtx >> 3 & 7];
        const double s = v * steps;
        double q;
        switch (vtx >> 1 & 3) {
        case 0: q = std::trunc(s); break; // UNVERIFIED: truncation toward zero
        case 1: q = std::round(s); break;
        case 2: q = std::nearbyint(s); break; // the default rounding mode: to nearest even
        default:
            q = std::floor(s);
            if (q != s && std::fmod(q, 2.0) == 0) q += 1;
            break;
        }
        return static_cast<int64_t>(q) * (256 / steps);
    }

    struct SVtx {
        int64_t x, y; // 1/256 pixel
        double z, rw; // window z, 1/W
        const Vtx* v;
    };

    // PA_CL_VTE_CNTL (R6xx registers): VTX_W0_FMT 0 takes W as 1/W; VTX_XY_FMT, VTX_Z_FMT: already divided.
    // Window x, y with pixel centres on the grid of .5 (PA_SU_VTX_CNTL PIX_CENTER), window z and 1/W.
    void window_f(const Vtx& v, double& x, double& y, double& z, double& rw) {
        using namespace mm;
        const uint32_t vte = R(kPaClVteCntl), mode = R(kPaSuScModeCntl), vtx = R(kPaSuVtxCntl), wo = R(kWindowOffset);
        float vp[6];
        for (int i = 0; i < 6; ++i) vp[i] = sqi::uf(R(kPaClVportXscale + 4 * i));
        // UNVERIFIED: IEEE single precision up to the fixed-point conversion (QUANT_MODE "from IEEE to fixed-point")
        const float* p = v.pos;
        const float w = vte >> 10 & 1 ? 1.0f / p[3] : p[3];
        float fx = vte >> 8 & 1 ? p[0] : p[0] * w, fy = vte >> 8 & 1 ? p[1] : p[1] * w;
        float fz = vte >> 9 & 1 ? p[2] : p[2] * w;
        if (vte & 1) fx *= vp[0];
        if (vte & 2) fx += vp[1];
        if (vte & 4) fy *= vp[2];
        if (vte & 8) fy += vp[3];
        if (vte & 16) fz *= vp[4];
        if (vte & 32) fz += vp[5];
        if (mode >> 16 & 1) fx += static_cast<float>(sext(wo & 0x7fff, 15)), fy += static_cast<float>(sext(wo >> 16 & 0x7fff, 15));
        if (!(vtx & 1)) fx += 0.5f, fy += 0.5f; // PIX_CENTER 0: centres at 0.0 move onto the grid of .5
        x = fx, y = fy, z = fz, rw = w;
    }

    // UNVERIFIED: primitives with a NaN or infinite window coordinate are dropped (PA_CL_NANINF_CNTL is not modelled)
    bool window_ok(double x, double y, double z, double rw) {
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(rw)) return false;
        if (std::fabs(x) < 0x1p24 && std::fabs(y) < 0x1p24) return true;
        return fail("window coordinates beyond +-2^24 are not modelled"), false;
    }

    bool window(const Vtx* v, SVtx& s) {
        double x, y, z, rw;
        window_f(*v, x, y, z, rw);
        if (!window_ok(x, y, z, rw)) return false;
        const uint32_t vtx = R(mm::kPaSuVtxCntl);
        s = {quantize(x, vtx), quantize(y, vtx), z, rw, v};
        return true;
    }

    static int64_t cross(const SVtx& a, const SVtx& b, const SVtx& c) {
        return (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
    }

    // edges: bit e set when edge (e, e + 1) belongs to the primitive's outline (quads and polygons have inner ones)
    void triangle(const Vtx* const* in, const Vtx* provoking, uint8_t edges = 7) {
        using namespace mm;
        ++count.triangles;
        prim_rtai(in, 3, provoking);
        const uint32_t mode = R(kPaSuScModeCntl);
        if ((R(kClipRectRule) & 0xffff) != 0xffff) fail("PA_SC_CLIPRECT_RULE: clip rectangles are not modelled");
        std::list<Vtx> pool;
        std::vector<const Vtx*> poly(in, in + 3);
        if (!cl_.off && !clip_polygon(poly, pool)) return;
        std::vector<SVtx> w(poly.size());
        for (size_t i = 0; i < poly.size(); ++i)
            if (!window(poly[i], w[i])) return;
        size_t f = 1;
        int64_t area = 0;
        for (; f + 1 < w.size() && !(area = cross(w[0], w[f], w[f + 1])); ++f) {}
        if (!area) return;
        // UNVERIFIED reading of FACE "0 - positive cross product is front (CCW)": counter-clockwise as seen on the
        // screen with y down, which is a negative cross product of the window coordinates (mesa r600_state.c
        // S_028814_FACE(!front_ccw) for window surfaces)
        const bool front = (area < 0) != static_cast<bool>(mode >> 2 & 1);
        if ((front && mode & 1) || (!front && mode & 2)) return void(++count.culled);
        // POLY_OFFSET_FRONT_ENABLE 11, POLY_OFFSET_BACK_ENABLE 12
        const bool offset = mode >> (front ? 11 : 12) & 1;
        double dz = 0;
        if (offset) {
            const SVtx t[3] = {w[0], w[f], w[f + 1]};
            double zmax = 0;
            for (const SVtx& x : w) zmax = std::max(zmax, std::fabs(x.z));
            dz = poly_offset(z_slope(t), zmax, !front);
        }
        // POLY_MODE 4:3 (0 off, 1 dual), POLYMODE_FRONT_PTYPE 7:5, POLYMODE_BACK_PTYPE 10:8 (0 points, 1 lines, 2 triangles)
        const uint32_t pm = mode >> 3 & 3;
        if (pm > 1) return fail("PA_SU_SC_MODE_CNTL POLY_MODE " + std::to_string(pm) + " is reserved");
        const uint32_t type = pm ? mode >> (front ? 5 : 8) & 7 : 2;
        if (type > 2)
            return fail(std::string("PA_SU_SC_MODE_CNTL POLYMODE_") + (front ? "FRONT" : "BACK") + "_PTYPE " +
                        std::to_string(type) + " is reserved");
        if (type < 2) {
            // UNVERIFIED: the outline of the unclipped polygon, points only at its vertices; the inner edges of quads
            // and polygons are not drawn, nor the edges along clip planes, which GL draws (GL 4.6 section 13.7)
            // USE_VTX_EDGE_FLAG: an edge is drawn when the vertex it starts at has a non-zero flag in VS_OUT_MISC_VEC y
            // (UNVERIFIED: GL's rule, GL 4.6 compatibility 10.1.17; the documents only name the flag)
            if (R(mm::kPaClVsOutCntl) >> 17 & 1)
                for (uint32_t e = 0; e < 3; ++e)
                    if (!sqi::fu(in[e]->misc[1])) edges &= static_cast<uint8_t>(~(1u << e));
            // line stipple with AUTO_RESET_CNTL 1: the counter restarts at the triangle and goes on over its edges
            // (UNVERIFIED: GL 2.1 section 3.5.4 restarts it per polygon; what the PA counts is undocumented)
            const bool stip = type && R(mm::kPaScModeCntl) >> 2 & 1;
            if (stip && (R(mm::kPaScLineStipple) >> 29 & 3) != 1) fail("line stipple of polygon edges without AUTO_RESET_CNTL 1 is not modelled");
            if (stip) stip_count_ = 0, edge_lines_ = true;
            for (uint32_t e = 0; e < 3; ++e)
                if (edges >> e & 1) {
                    if (type) line(in[e], in[(e + 1) % 3], provoking, front, offset ? &dz : nullptr);
                    else point(in[e], provoking, front, offset ? &dz : nullptr);
                }
            edge_lines_ = false;
            return;
        }
        prim_ = PrimCtx{};
        for (size_t i = 1; i + 1 < w.size(); ++i) {
            SVtx s[3] = {w[0], w[i], w[i + 1]};
            int64_t a = cross(s[0], s[1], s[2]);
            if (!a) continue;
            if (offset)
                for (SVtx& x : s) x.z += dz;
            if (a < 0) std::swap(s[1], s[2]), a = -a;
            raster(s, a, front, provoking);
        }
    }

    // Top-left fill rule at pixel centres (UNVERIFIED: not in the documents; GL and D3D rule)
    void raster(const SVtx* s, int64_t area, bool front, const Vtx* provoking) {
        Rect r = scissor();
        const int64_t minx = std::min({s[0].x, s[1].x, s[2].x}), maxx = std::max({s[0].x, s[1].x, s[2].x});
        const int64_t miny = std::min({s[0].y, s[1].y, s[2].y}), maxy = std::max({s[0].y, s[1].y, s[2].y});
        const int64_t ext = ms_.on ? 128 : 0; // samples up to half a pixel from the centre
        int32_t x0 = std::max<int64_t>(r.x0, (minx - 128 - ext + 255) >> 8), x1 = std::min<int64_t>(r.x1 - 1, (maxx - 128 + ext) >> 8);
        int32_t y0 = std::max<int64_t>(r.y0, (miny - 128 - ext + 255) >> 8), y1 = std::min<int64_t>(r.y1 - 1, (maxy - 128 + ext) >> 8);
        if (x0 > x1 || y0 > y1) return;
        struct Edge {
            int64_t ax, ay, dx, dy;
            bool tl;
            int64_t at(int64_t px, int64_t py) const { return dx * (py - ay) - dy * (px - ax); }
        } e[3];
        for (int i = 0; i < 3; ++i) {
            const SVtx &a = s[i], &b = s[(i + 1) % 3];
            e[i] = {a.x, a.y, b.x - a.x, b.y - a.y, false};
            // lines: ties in where the edge's inward normal points along the major direction, so a centre on the
            // start is in and one on the end out (the diamond exit rule of PA_SC_LINE_CNTL LAST_PIXEL; UNVERIFIED rule)
            const int64_t d = e[i].dx * line_dir_[1] - e[i].dy * line_dir_[0];
            e[i].tl = d ? d > 0 : e[i].dy < 0 || (e[i].dy == 0 && e[i].dx > 0);
        }
        // PA_SC_AA_MASK: ULC 7:0, URC 15:8, LLC 23:16, LRC 31:24, sample 0 in the LSB
        const uint32_t aa = R(mm::kPaScAaMask), all = (1u << ms_.n) - 1;
        auto inside = [&](int64_t px, int64_t py) {
            for (const Edge& g : e) {
                const int64_t v = g.at(px, py);
                if (v < 0 || (v == 0 && !g.tl)) return false;
            }
            return true;
        };
        // the samples covered: at their locations with MSAA_ENABLE, else all from the pixel centre
        auto covered = [&](int32_t x, int32_t y) -> uint8_t {
            if (x < x0 || x > x1 || y < y0 || y > y1) return 0;
            if (stip_.on) { // the counter steps along the major axis, a pattern bit per REPEAT_COUNT + 1 pixels
                const uint64_t i = stip_count_ + static_cast<uint64_t>(((line_dir_[0] ? x : y) - stip_.first) * stip_.step);
                if (!(stip_.pattern >> (i / stip_.factor & 15) & 1)) return 0;
            }
            const uint32_t m = aa >> (8 * ((y & 1) * 2 + (x & 1))) & all;
            const int64_t px = int64_t{x} * 256 + 128, py = int64_t{y} * 256 + 128;
            if (!m || !ms_.on) return static_cast<uint8_t>(m && inside(px, py) ? m : 0);
            uint32_t c = 0;
            for (uint32_t k = 0; k < ms_.n; ++k) c |= uint32_t{inside(px + ms_.loc[k][0] * 16, py + ms_.loc[k][1] * 16)} << k;
            return static_cast<uint8_t>(c & m);
        };
        std::vector<Quad> quads;
        for (int32_t qy = y0 & ~1; qy <= y1; qy += 2)
            for (int32_t qx = x0 & ~1; qx <= x1; qx += 2) {
                Quad q{qx, qy, 0, {}};
                for (int k = 0; k < 4; ++k) {
                    q.smask[k] = covered(qx + (k & 1), qy + (k >> 1));
                    if (q.smask[k]) q.mask |= static_cast<uint8_t>(1u << k);
                }
                if (q.mask) quads.push_back(q);
            }
        if (quads.empty()) return;
        count.quads += quads.size();
        pixels(s, area, front, provoking, quads);
    }

    struct Quad {
        int32_t x, y;
        uint8_t mask;
        uint8_t smask[4]; // the samples each pixel covers
    };

    struct Out {
        uint32_t c[8][4];
        uint32_t z = 0;
        uint32_t colors = 0;
        bool depth = false;
        double zi = 0; // window z interpolated at the pixel centre
        double zs[8] = {}; // at the sample locations
        uint32_t sref = 0; // green of the Z export
        uint32_t cov = 0;  // alpha of the Z export (COVERAGE_TO_MASK_ENABLE)
        bool zexp = false; // a Z export, of depth or of the coverage alpha
        uint8_t smask = 1;
        bool front = true;
    };

    void pixels(const SVtx* s, int64_t area, bool front, const Vtx* provoking, const std::vector<Quad>& quads) {
        using namespace mm;
        const uint32_t c0 = R(kSpiPsInControl0), c1 = R(kSpiPsInControl1);
        const uint32_t ninterp = c0 & 0x3f;
        if (c0 >> 15 & 0xf) fail("SPI_PS_IN_CONTROL_0 PARAM_GEN is not modelled");
        if (c1 & 1 || c1 >> 24 & 1) fail("SPI_PS_IN_CONTROL_1 GEN_INDEX_PIX and FIXED_PT_POSITION are not modelled");
        if (R(kSpiFogCntl) & 1) fail("SPI_FOG_CNTL PASS_FOG_THROUGH_PS is not modelled");
        if (c0 >> 8 & 1 && !(R(kSpiInputZ) & 1))
            fail("SPI_PS_IN_CONTROL_0 POSITION_ENA without SPI_INPUT_Z PROVIDE_Z_TO_SPI (UNVERIFIED: mesa r600_state.c:2607)");
        const bool persp_off = R(kPaSuScModeCntl) >> 20 & 1; // PERSP_CORR_DIS
        const std::vector<uint32_t> sprite_ins = sprite_inputs(ninterp);
        const bool linear_ok = c0 >> 29 & 1, persp_ok = c0 >> 28 & 1 || !linear_ok;
        const uint32_t vs_exports = (R(kSpiVsOutConfig) >> 1 & 31) + 1;
        // Input i: GPR i (3D guide 3.7), the VS parameter of its SEMANTIC or DEFAULT_VAL
        struct In {
            int param;
            bool flat, linear;
            uint32_t def;
        };
        std::vector<In> ins(ninterp);
        for (uint32_t i = 0; i < ninterp; ++i) {
            const uint32_t c = R(kSpiPsInputCntl0 + 4 * i), sem = c & 0xff;
            In& in = ins[i];
            in.param = -1;
            for (uint32_t k = 0; k < vs_exports; ++k)
                if ((R(kSpiVsOutId0 + k / 4 * 4) >> (k % 4 * 8) & 0xff) == sem) in.param = static_cast<int>(k);
            in.flat = R(kSpiInterpControl0) & 1 && c >> 10 & 1;
            in.linear = c >> 12 & 1;
            in.def = c >> 8 & 3;
            // SEL_CENTROID 11 and SEL_SAMPLE 18: one sample at the pixel centre without multisampling
            if (ms_.on && (c >> 11 & 1 || c >> 18 & 1)) fail("SPI_PS_INPUT_CNTL SEL_CENTROID and SEL_SAMPLE with multisampling are not modelled");
            if (c >> 13 & 0xf) fail("SPI_PS_INPUT_CNTL CYL_WRAP is not modelled");
            if (in.param >= 0)
                for (int k = 0; k < 3; ++k)
                    if (!(s[k].v->params >> in.param & 1))
                        fail("PS input " + std::to_string(i) + " reads VS parameter " + std::to_string(in.param) + " that the VS did not export");
            if (!in.flat && in.param >= 0 && (in.linear ? !linear_ok : !persp_ok))
                fail("PS input " + std::to_string(i) + (in.linear ? " is linear without LINEAR_GRADIENT_ENA" : " is perspective without PERSP_GRADIENT_ENA"));
        }
        Stage st = stage(true);
        const uint32_t exp_mode = R(kSqPgmExportsPs) & 31;
        if (!exp_mode) fail("SQ_PGM_EXPORTS_PS EXPORT_MODE 0 is illegal");
        const uint32_t colors = exp_mode >> 1;
        const bool zexp = exp_mode & 1;
        const uint32_t wave = chip_info(chip_).wave;
        Lanes l;
        std::vector<Out> out;
        for (size_t first = 0; first < quads.size(); first += wave / 4) {
            const uint32_t nq = static_cast<uint32_t>(std::min<size_t>(wave / 4, quads.size() - first));
            l.resize(nq * 4);
            out.assign(nq * 4, Out{});
            for (uint32_t q = 0; q < nq; ++q)
                for (uint32_t k = 0; k < 4; ++k) {
                    const uint32_t lane = q * 4 + k;
                    const Quad& qd = quads[first + q];
                    l.active[lane] = qd.mask >> k & 1;
                    const int64_t px = int64_t{qd.x + static_cast<int32_t>(k & 1)} * 256 + 128;
                    const int64_t py = int64_t{qd.y + static_cast<int32_t>(k >> 1)} * 256 + 128;
                    // barycentrics of the oriented vertices at the pixel centre
                    double b[3];
                    for (int i = 0; i < 3; ++i) {
                        const SVtx &a = s[(i + 1) % 3], &c = s[(i + 2) % 3];
                        b[i] = static_cast<double>((c.x - a.x) * (py - a.y) - (c.y - a.y) * (px - a.x)) / static_cast<double>(area);
                    }
                    out[lane].front = front;
                    // relative to vertex 0, so that a constant attribute stays exact
                    auto lerp = [](const double* w, double a0, double a1, double a2) { return a0 + w[1] * (a1 - a0) + w[2] * (a2 - a0); };
                    out[lane].zi = lerp(b, s[0].z, s[1].z, s[2].z);
                    out[lane].smask = qd.smask[k];
                    for (uint32_t m = 0; m < ms_.n; ++m) {
                        double bs[3];
                        const int64_t sx = px + (ms_.on ? ms_.loc[m][0] * 16 : 0), sy = py + (ms_.on ? ms_.loc[m][1] * 16 : 0);
                        for (int i = 0; i < 3; ++i) {
                            const SVtx &a = s[(i + 1) % 3], &c = s[(i + 2) % 3];
                            bs[i] = static_cast<double>((c.x - a.x) * (sy - a.y) - (c.y - a.y) * (sx - a.x)) / static_cast<double>(area);
                        }
                        out[lane].zs[m] = lerp(bs, s[0].z, s[1].z, s[2].z);
                    }
                    double bp[3], sum = 0;
                    for (int i = 0; i < 3; ++i) sum += bp[i] = b[i] * s[i].rw;
                    for (int i = 0; i < 3; ++i) bp[i] = sum != 0 ? bp[i] / sum : b[i];
                    for (uint32_t i = 0; i < ninterp; ++i) {
                        uint32_t* g = l.reg(lane, i);
                        const In& in = ins[i];
                        if (in.param < 0) {
                            static const uint32_t kDef[4][4] = {{0, 0, 0, 0}, {0, 0, 0, sqi::kOne}, {sqi::kOne, sqi::kOne, sqi::kOne, 0},
                                                                {sqi::kOne, sqi::kOne, sqi::kOne, sqi::kOne}};
                            std::copy(kDef[in.def], kDef[in.def] + 4, g);
                            continue;
                        }
                        for (int c = 0; c < 4; ++c) {
                            if (in.flat) {
                                g[c] = provoking->param[in.param][c];
                                continue;
                            }
                            const double* w = in.linear || persp_off ? b : bp;
                            const double v = lerp(w, sqi::uf(s[0].v->param[in.param][c]), sqi::uf(s[1].v->param[in.param][c]),
                                                  sqi::uf(s[2].v->param[in.param][c]));
                            g[c] = sqi::fu(static_cast<float>(v));
                        }
                    }
                    for (uint32_t i : sprite_ins) sprite_coords(l.reg(lane, i), px, py);
                    // POSITION_ENA; UNVERIFIED: x, y at the pixel centre, interpolated z and W (mesa sfn_nir.cpp:808
                    // nir_lower_fragcoord_wtrans: the shader computes 1/W)
                    if (c0 >> 8 & 1) {
                        uint32_t* g = l.reg(lane, c0 >> 10 & 31);
                        const double z = lerp(b, s[0].z, s[1].z, s[2].z), rw = lerp(b, s[0].rw, s[1].rw, s[2].rw);
                        g[0] = sqi::fu(static_cast<float>(px) / 256), g[1] = sqi::fu(static_cast<float>(py) / 256);
                        g[2] = sqi::fu(static_cast<float>(z)), g[3] = sqi::fu(static_cast<float>(1.0 / rw));
                    }
                    if (c1 >> 8 & 1) { // FRONT_FACE_ENA
                        uint32_t* g = l.reg(lane, c1 >> 12 & 31);
                        g[c1 >> 9 & 3] = c1 >> 11 & 1 ? front : sqi::fu(front ? 1.0f : -1.0f);
                    }
                }
            st.exp = [&](uint32_t type, uint32_t base, uint32_t lane, const uint32_t c[4], uint32_t mask) {
                Out& o = out[lane];
                if (type != 0) return fail("PS position or parameter export");
                // Z export: red, green the stencil reference with STENCIL_REF_EXPORT_ENABLE, alpha that of alpha to mask
                // with COVERAGE_TO_MASK_ENABLE (DB_SHADER_CONTROL)
                const uint32_t sc = R(kDbShaderControl);
                if (base == 61 ? (sc & 1 && !(mask & 1)) || (sc >> 7 & 1 && !(mask & 8)) || !(sc & 0x81) : mask != 0xf)
                    fail("PS export with a component mask");
                if (base < 8) {
                    if (base >= colors) fail("PS exports colour " + std::to_string(base) + " beyond SQ_PGM_EXPORTS_PS");
                    std::copy(c, c + 4, o.c[base]);
                    o.colors |= 1u << base;
                } else if (base == 61) {
                    if (!zexp) fail("PS exports Z without SQ_PGM_EXPORTS_PS Z");
                    if (sc >> 1 & 1 && !(mask & 2)) fail("STENCIL_REF_EXPORT_ENABLE without green in the Z export");
                    o.z = c[0], o.sref = c[1], o.cov = c[3], o.zexp = true, o.depth = sc & 1;
                } else {
                    fail("PS export ARRAY_BASE " + std::to_string(base) + " is not modelled");
                }
            };
            run(st, l);
            for (uint32_t lane = 0; lane < nq * 4; ++lane) {
                if (!l.active[lane]) continue;
                const Out& o = out[lane];
                if (!o.colors && !o.zexp) { // killed
                    if (!(R(kDbShaderControl) >> 6 & 1)) fail("PS kills pixels without DB_SHADER_CONTROL KILL_ENABLE");
                    continue;
                }
                if (o.colors != (1u << colors) - 1 || o.zexp != zexp)
                    fail("PS exports do not match SQ_PGM_EXPORTS_PS");
                const Quad& qd = quads[first + lane / 4];
                fragment(qd.x + static_cast<int32_t>(lane & 1), qd.y + static_cast<int32_t>(lane >> 1 & 1), o);
            }
        }
    }

    static bool compare(uint32_t fn, double a, double b) {
        switch (fn & 7) {
        case 0: return false;
        case 1: return a < b;
        case 2: return a == b;
        case 3: return a <= b;
        case 4: return a > b;
        case 5: return a != b;
        case 6: return a >= b;
        default: return true;
        }
    }

    void fragment(int32_t x, int32_t y, const Out& o) {
        using namespace mm;
        ++count.pixels;
        const uint32_t at = R(kSxAlphaTestControl);
        if (at & 8 && !(at >> 8 & 1) && o.colors & 1 &&
            !compare(at, sqi::uf(o.c[0][3]), sqi::uf(R(kSxAlphaRef))))
            return;
        const uint32_t cc = R(kCbColorControl);
        const uint32_t special = cc >> 4 & 7;
        if (special == 7) {
            if (db_.ok || db_.copy) return fail("SPECIAL_RESOLVE_BOX with depth or stencil tests is not modelled");
            return resolve_pixel(x, y);
        }
        if (special == 6) return; // the model keeps every sample: nothing to expand
        uint32_t m = o.smask;
        if (R(kDbAlphaToMask) & 1) m &= alpha_mask(x, y, o);
        if (db_.copy) {
            if (ms_.n > 1) return fail("DEPTH_COPY of multisampled depth is not modelled (broken on R6xx: Mesa r600_blit.c:129)");
            return db_copy(x, y);
        }
        for (uint32_t k = 0; k < ms_.n; ++k) {
            if (!(m >> k & 1)) continue;
            if (db_.ok && !db_test(x, y, o, k)) continue;
            if (!(R(kDbRenderControl) >> 11 & 1)) ++zpass_[backend_of(y)]; // ZPASS_INCREMENT_DISABLE
            if (special == 1) continue;
            if (special) return fail("CB_COLOR_CONTROL SPECIAL_OP " + std::to_string(special) + " is not modelled");
            if (cc & 0xd) return fail("CB_COLOR_CONTROL fog, dither and degamma are not modelled");
            for (uint32_t n = 0; n < 8; ++n) {
                const uint32_t src = cc & 2 ? 0 : n;
                if (!(o.colors >> src & 1)) continue;
                cb_pixel(n, x, y, o.c[src], k, n == 0 && o.colors >> 1 & 1 ? o.c[1] : nullptr);
            }
        }
    }

    // DB_ALPHA_TO_MASK (UNVERIFIED register: Mesa r600d.h, r600_state.c:368): the alpha of colour 0 covers the
    // samples whose thresholds (i + offset / 4) / n it reaches; UNVERIFIED that offset 2 gives (i + 0.5) / n and that
    // the lowest samples come first
    uint32_t alpha_mask(int32_t x, int32_t y, const Out& o) {
        const uint32_t am = R(mm::kDbAlphaToMask);
        if (am >> 16 & 1 || (am >> 8 & 0xff) != 0xaa) return fail("DB_ALPHA_TO_MASK offsets other than 2 without OFFSET_ROUND are not modelled"), ~0u;
        if (ms_.n < 2) return fail("DB_ALPHA_TO_MASK without multisampling"), ~0u;
        const bool cov = R(mm::kDbShaderControl) >> 7 & 1; // COVERAGE_TO_MASK_ENABLE: the Z export's alpha
        if (cov ? !o.zexp : !(o.colors & 1)) return fail("DB_ALPHA_TO_MASK without colour export 0 or Z export"), ~0u;
        (void)x, (void)y;
        const float a = sqi::uf(cov ? o.cov : o.c[0][3]);
        uint32_t m = 0;
        for (uint32_t i = 0; i < ms_.n; ++i)
            if (a >= (static_cast<float>(i) + 0.5f) / static_cast<float>(ms_.n)) m |= 1u << i;
        return m;
    }

    // SPECIAL_RESOLVE_BOX (R6xx registers CB_COLOR_CONTROL): "read from target 0, sum all covered samples, divide by
    // the number of samples, and write to target 1, which is one-sample". UNVERIFIED: sRGB averaged as linear values,
    // the result rounded like a shader export; CB masks and CB_SHADER_CONTROL as Mesa r600_state.c:1508, 1541 has them
    void resolve_pixel(int32_t x, int32_t y) {
        using namespace mm;
        const CbSurf &a = cb_[0], &b = cb_[1];
        if (!a.ok || !b.ok) return fail("SPECIAL_RESOLVE_BOX without targets 0 and 1");
        if (ms_.n < 2) return fail("SPECIAL_RESOLVE_BOX without multisampling");
        const uint32_t want = r700() ? 0xfu : 0xffu;
        if (R(kCbTargetMask) != want || R(kCbShaderMask) != want || R(kCbShaderControl) != 1)
            return fail("SPECIAL_RESOLVE_BOX: CB_TARGET_MASK, CB_SHADER_MASK or CB_SHADER_CONTROL other than Mesa's");
        if ((a.info ^ b.info) & (0x3fu << 2 | 7u << 12 | 3u << 16 | 3u))
            return fail("SPECIAL_RESOLVE_BOX between formats, number types or swaps is not modelled");
        const sqi::Fmt& f = a.fmt;
        const uint32_t number = f.flt ? 7 : a.info >> 12 & 7, swap = a.info >> 16 & 3, endian = a.info & 3;
        if (number == 4 || number == 5) return fail("SPECIAL_RESOLVE_BOX of integers is not modelled");
        const Surf &s0 = a.surf, &s1 = b.surf;
        if (x < 0 || y < 0 || uint32_t(x) >= std::min(s0.pitch, s1.pitch) || uint32_t(y) >= std::min(s0.height, s1.height))
            return fail("SPECIAL_RESOLVE_BOX: pixels beyond the surfaces");
        const uint64_t from = surf_offset(s0, uint32_t(x), uint32_t(y), 0), to = surf_offset(s1, uint32_t(x), uint32_t(y), 0);
        uint8_t *p = at(from, s0.bpe), *q = at(to, b.ebpe);
        if (!p || !q) return fail("SPECIAL_RESOLVE_BOX: pixels outside VRAM");
        cache_read(cbc_, "CB", 0, from, s0.bpe);
        uint32_t off[4] = {}, bit = 0;
        for (uint32_t k = 0; k < f.nch; ++k) off[k] = bit, bit += f.w[k];
        double sum[4] = {};
        for (uint32_t k = 0; k < ms_.n; ++k) {
            uint8_t px[16];
            std::memcpy(px, p + k * a.ebpe, a.ebpe);
            sqi::byte_swap(px, a.ebpe, endian);
            for (uint32_t i = 0; i < f.nch; ++i)
                sum[i] += to_float(get_bits(px, off[i], f.w[i]), f.w[i], number, swap_src(f.nch, swap, i) == 3);
        }
        uint8_t px[16] = {};
        const bool truncate = b.info >> 25 & 1;
        for (uint32_t i = 0; i < f.nch; ++i)
            put_bits(px, off[i], f.w[i], from_shader(0, sum[i] / ms_.n, f.w[i], number, truncate, 1, swap_src(f.nch, swap, i) == 3));
        sqi::byte_swap(px, b.ebpe, endian);
        std::memcpy(q, px, b.ebpe);
        cache_wrote(0, to, b.ebpe, s1.array_mode >= k1DTiledThin1 ? 1 : 0);
    }

    // --- CB ---

    struct CbSurf {
        Surf surf; // elements of all samples of a pixel
        sqi::Fmt fmt;
        uint32_t info = 0, ebpe = 0; // bytes of a sample
        uint32_t slice_start = 0, slice_max = 0; // CB_COLOR*_VIEW
        bool ok = false;
    };

    // RenderTargetArrayIndex of the primitive (PA_CL_VS_OUT_CNTL USE_VTX_RENDER_TARGET_INDX: VS_OUT_MISC_VEC z)
    uint32_t rtai_ = 0;
    // The slice of a view: SLICE_START plus the index, SLICE_START past SLICE_MAX (R6xx registers CB_COLOR*_VIEW)
    uint32_t view_slice(uint32_t start, uint32_t max) const { return start + rtai_ > max ? start : start + rtai_; }
    void prim_rtai(const Vtx* const* v, size_t n, const Vtx* provoking) {
        using namespace mm;
        rtai_ = 0;
        const uint32_t oc = R(kPaClVsOutCntl);
        if (!(oc >> 18 & 1)) return;
        if (!(oc >> 21 & 1)) return fail("PA_CL_VS_OUT_CNTL USE_VTX_RENDER_TARGET_INDX without VS_OUT_MISC_VEC_ENA");
        if ((R(kVgtGsMode) & 3) != 3)
            return fail("USE_VTX_RENDER_TARGET_INDX is \"only valid for WGF Geometry Shader\" (R6xx registers PA_CL_VS_OUT_CNTL)");
        rtai_ = sqi::fu(provoking->misc[2]);
        for (size_t i = 0; i < n; ++i)
            if (sqi::fu(v[i]->misc[2]) != rtai_)
                return fail("render target index differs across a primitive: which vertex the PA takes is UNVERIFIED");
    }

    // PA_SC_AA_CONFIG, PA_SC_MODE_CNTL MSAA_ENABLE and the sample locations of the draw
    struct Ms {
        uint32_t n = 1;
        bool on = false;
        int32_t loc[8][2] = {}; // 1/16 pixel from the centre, y down
    } ms_;

    void ms_setup() {
        using namespace mm;
        ms_ = Ms{};
        const uint32_t cfg = R(kPaScAaConfig), dist = cfg >> 13 & 15;
        ms_.n = 1u << (cfg & 3), ms_.on = R(kPaScModeCntl) & 1;
        if (cfg & ~(3u | 15u << 13)) fail("PA_SC_AA_CONFIG AA_MASK_CENTROID_DTMN is not modelled");
        if (ms_.on && ms_.n == 1) fail("PA_SC_MODE_CNTL MSAA_ENABLE with MSAA_NUM_SAMPLES 0 (R6xx registers: must not)");
        if (ms_.n == 1) {
            if (dist) fail("PA_SC_AA_CONFIG MAX_SAMPLE_DIST should be 0 without antialiasing (R6xx registers)");
            return;
        }
        // the R600 reads the config registers, the others the context ones (UNVERIFIED: Mesa r600_state.c:1307)
        const bool r600 = chip_ == Chip::kR600;
        uint32_t w[2] = {R(kPaScAaSampleLocsMctx), R(kPaScAaSampleLocsMctx + 4)};
        if (r600) w[0] = R(ms_.n == 2 ? kPaScAaSampleLocs2s : ms_.n == 4 ? kPaScAaSampleLocs2s + 4 : kPaScAaSampleLocs2s + 8),
                  w[1] = R(kPaScAaSampleLocs2s + 12);
        uint32_t far = 0;
        for (uint32_t k = 0; k < ms_.n; ++k) {
            const uint32_t v = w[k / 4] >> (k % 4 * 8);
            ms_.loc[k][0] = sext(v & 15, 4), ms_.loc[k][1] = sext(v >> 4 & 15, 4);
            far = std::max<uint32_t>({far, uint32_t(std::abs(ms_.loc[k][0])), uint32_t(std::abs(ms_.loc[k][1]))});
        }
        if (ms_.on && dist < far) fail("PA_SC_AA_CONFIG MAX_SAMPLE_DIST below the sample locations");
        if (dist > 8) fail("PA_SC_AA_CONFIG MAX_SAMPLE_DIST above 8 (R6xx registers)");
    }

    // CB_COLOR*_TILE, _FRAG, _MASK of a TILE_FRAG_ENABLE target of ns samples: CMASK of (CMASK_BLOCK_MAX + 1) * 128
    // bytes, FMASK of ns * log2(ns) * 8 bytes per 8x8 tile (UNVERIFIED: Linux r600_cs.c:474-505), both covering the
    // surface. The model keeps every sample in the surface and never reads FMASK; CMASK must hold the state Mesa
    // starts with, 0xcc (UNVERIFIED: Mesa r600_texture.c:1034)
    void cb_masks(uint32_t n, const Surf& s, uint32_t ns) {
        using namespace mm;
        const std::string name = "CB_COLOR" + std::to_string(n);
        const uint32_t mask = R(kCbColor0Mask + 4 * n), log2 = ns == 2 ? 1 : ns == 4 ? 2 : 3;
        const uint64_t cmask = uint64_t{R(kCbColor0Tile + 4 * n)} << 8, fmask = uint64_t{R(kCbColor0Frag + 4 * n)} << 8;
        const uint64_t cbytes = uint64_t{(mask & 0xfff) + 1} * 128, tiles = uint64_t{(mask >> 12) + 1};
        const uint64_t fbytes = uint64_t{ns} * log2 * 8 * tiles, pixels = uint64_t{s.pitch} * s.height;
        if ((mask & 0xfff) + 1 < (pixels + 16383) / 16384) return fail(name + "_MASK CMASK_BLOCK_MAX below the surface");
        if (tiles < pixels / 64) return fail(name + "_MASK FMASK_TILE_MAX below the surface");
        const uint64_t lo = s.base, hi = s.base + surf_slice_bytes(s);
        if ((cmask < hi && lo < cmask + cbytes) || (fmask < hi && lo < fmask + fbytes) || (cmask < fmask + fbytes && fmask < cmask + cbytes))
            return fail(name + ": CMASK, FMASK and the surface overlap");
        const uint8_t* c = at(cmask, cbytes);
        if (!c || !at(fmask, fbytes)) return fail(name + ": CMASK or FMASK outside VRAM");
        for (uint64_t i = 0; i < cbytes; ++i)
            if (c[i] != 0xcc) return fail(name + ": CMASK not in the state 0xcc (UNVERIFIED: Mesa r600_texture.c:1034)");
    }

    CbSurf cb_[8];

    // Multisampled colour the CB drew into holds fragments by FMASK until SPECIAL_EXPAND_SAMPLES "expand[s] to a
    // separate color per sample" (R6xx registers CB_COLOR_CONTROL); the model keeps samples, but tracks the state
    std::set<uint64_t> ms_compressed_;
    void ms_compression() {
        const uint32_t special = R(mm::kCbColorControl) >> 4 & 7;
        if (special == 6) {
            if (ms_.n < 2 || !cb_[0].ok) return fail("SPECIAL_EXPAND_SAMPLES without a multisampled target 0");
            for (uint32_t t = 1; t < 8; ++t)
                if (cb_[t].ok) return fail("SPECIAL_EXPAND_SAMPLES of more than target 0 is not modelled");
            ms_compressed_.erase(cb_[0].surf.base);
            return;
        }
        if (special != 0 || ms_.n < 2) return;
        for (const CbSurf& c : cb_)
            if (c.ok) ms_compressed_.insert(c.surf.base);
    }

    // Dual source blending: target 0 blends with SRC1 factors, target 1 is its second source without a surface or
    // a CB_TARGET_MASK (UNVERIFIED: Mesa r600_state.c:1355, r600_state_common.c:801)
    bool dual_source() {
        using namespace mm;
        const uint32_t cc = R(kCbColorControl), bc = R(cc >> 7 & 1 ? kCbBlend0Control : kCbBlendControl);
        bool src1 = false;
        for (uint32_t sh : {0u, 8u, 16u, 24u}) src1 |= (bc >> sh & 31) >= 15 && (bc >> sh & 31) <= 18;
        return cc >> 8 & 1 && src1 && !(R(kCbTargetMask) >> 4 & 15);
    }

    // CB_COLORn_* of the R6xx registers, checked at each draw
    bool cb_surface(uint32_t n, CbSurf& cs) {
        using namespace mm;
        cs = CbSurf{};
        if (n == 1 && dual_source()) return false;
        // the resolve writes target 1 without its CB_SHADER_MASK bits on R7xx (UNVERIFIED: Mesa r600_state.c:1541)
        const bool resolve_dst = n == 1 && (R(kCbColorControl) >> 4 & 7) == 7;
        if (!(R(kCbColor0Info + 4 * n) >> 2 & 0x3f) || (!resolve_dst && !(R(kCbShaderMask) >> (4 * n) & 15))) return false;
        const uint32_t info = R(kCbColor0Info + 4 * n), size = R(kCbColor0Size + 4 * n), view = R(kCbColor0View + 4 * n);
        // NUMBER_TYPE "is ignored if FORMAT specifies a number type": the _FLOAT formats are float
        const uint32_t format = info >> 2 & 0x3f, mode = info >> 8 & 0xf;
        const uint32_t number = sqi::fmt_info(format).flt ? 7 : info >> 12 & 7;
        const std::string name = "CB_COLOR" + std::to_string(n);
        cs.info = info;
        cs.fmt = sqi::fmt_info(format);
        if (!cs.fmt.bytes || cs.fmt.bc || cs.fmt.pf == 2 || ((format == 17 || format == 28) && !(n == 0 && R(kDbRenderControl) & 4)) || format == 19) return fail(name + "_INFO FORMAT " + std::to_string(format) + " is not modelled"), false;
        if (number == 2 || number == 3) return fail(name + "_INFO NUMBER_TYPE " + std::to_string(number) + " is not modelled"), false;
        if (number == 6 && format != 26) return fail(name + "_INFO NUMBER_SRGB: only COLOR_8_8_8_8 allows sRGB (R6xx registers)"), false;
        if ((format == 13 || format == 29 || format == 34) && number != 4 && number != 5 && number != 7)
            return fail(name + "_INFO FORMAT " + std::to_string(format) + " is float, UINT or SINT only (R6xx registers)"), false;
        // samples: those of PA_SC_AA_CONFIG, one in target 1 of a resolve
        const uint32_t tile = info >> 18 & 3, ns = resolve_dst ? 1 : ms_.n;
        if (tile == 1 || tile == 3) return fail(name + "_INFO TILE_MODE " + std::to_string(tile) + " is not modelled"), false;
        if (ns > 1 && tile != 2)
            return fail(name + ": multisampled without CMASK and FMASK (UNVERIFIED lockup: Mesa r600_blit.c:129)"), false;
        if (ns > 1 && mode != k2DTiledThin1) return fail(name + ": multisampled surfaces are 2D tiled (UNVERIFIED: libdrm radeon_surface.c:411)"), false;
        if (ns == 1 && tile == 2 && (r700() || n != 1))
            return fail(name + "_INFO TILE_FRAG_ENABLE of a single sample is modelled for R6xx resolve targets only"), false;
        if (n == 1 && ns == 1 && ms_.n > 1 && !r700() && tile != 2)
            return fail(name + ": R6xx resolve target without CMASK and FMASK (UNVERIFIED lockup: Mesa r600_state.c:1001)"), false;
        if (info >> 26 & 1) return fail(name + "_INFO TILE_COMPACT is not modelled"), false;
        const bool integer = number == 4 || number == 5, flt = number == 7;
        const bool bypass = info >> 22 & 1, clamp = info >> 20 & 1, f32 = info >> 23 & 1;
        if (integer && !bypass) fail(name + "_INFO: UINT and SINT need BLEND_BYPASS");
        if (clamp && (flt || bypass)) fail(name + "_INFO: BLEND_CLAMP must be zero for float and with BLEND_BYPASS");
        uint32_t maxw = 0;
        for (uint32_t i = 0; i < cs.fmt.nch; ++i) maxw = std::max<uint32_t>(maxw, cs.fmt.w[i]);
        if (!integer && f32 != ((flt && maxw > 16) || (!flt && maxw > 12)))
            fail(name + "_INFO BLEND_FLOAT32 must be set exactly for float components over 16 bits and others over 12");
        if (info >> 27 & 1 && (!clamp || f32 || maxw > 11 || (number != 0 && number != 1)))
            fail(name + "_INFO SOURCE_FORMAT EXPORT_NORM needs BLEND_CLAMP and UNORM/SNORM components of up to 11 bits");
        Surf& s = cs.surf;
        s.base = (uint64_t{R(kCbColor0Base + 4 * n)} << 8) + (mode == kLinearGeneral ? (view & 0xff) : 0);
        s.array_mode = mode;
        s.pitch = ((size & 0x3ff) + 1) * 8;
        const uint64_t elems = (uint64_t{size >> 10 & 0xfffff} + 1) * 64;
        s.bpe = cs.fmt.bytes * ns, cs.ebpe = cs.fmt.bytes;
        s.height = static_cast<uint32_t>(elems / s.pitch);
        if (elems % s.pitch) fail(name + "_SIZE SLICE_TILE_MAX does not give whole rows of PITCH_TILE_MAX");
        if (mode != kLinearGeneral) {
            cs.slice_start = view & 0x7ff, cs.slice_max = view >> 13 & 0x7ff, s.slices = cs.slice_max + 1;
            if (cs.slice_start > cs.slice_max) fail(name + "_VIEW SLICE_START beyond SLICE_MAX");
        }
        if (mode == kLinearGeneral && s.base % s.bpe) fail(name + " LINEAR_GENERAL start not element aligned (CB_COLOR*_VIEW)");
        std::string why;
        s.t = tiling();
        if (!surf_check(s, why)) return fail(name + ": " + why), false;
        if (tile == 2) cb_masks(n, s, ms_.n);
        return cs.ok = true;
    }

    static float trunc12(float f) { return sqi::uf(sqi::fu(f) & ~0x7ffu); }

    // Shader channel of framebuffer component k: COMP_SWAP table of CB_COLOR*_INFO
    static uint32_t swap_src(uint32_t nch, uint32_t swap, uint32_t k) {
        static const uint8_t t[4][4][4] = {
            {{0}, {1}, {2}, {3}},
            {{0, 1}, {0, 3}, {1, 0}, {3, 0}},
            {{0, 1, 2}, {0, 1, 3}, {2, 1, 0}, {3, 1, 0}},
            {{0, 1, 2, 3}, {2, 1, 0, 3}, {3, 2, 1, 0}, {3, 0, 1, 2}},
        };
        return t[nch - 1][swap][k];
    }

    static uint64_t get_bits(const uint8_t* p, uint32_t off, uint32_t w) {
        uint64_t v = 0;
        for (uint32_t i = 0; i < w; ++i) v |= uint64_t{p[(off + i) / 8] >> ((off + i) % 8) & 1u} << i;
        return v;
    }
    static void put_bits(uint8_t* p, uint32_t off, uint32_t w, uint64_t v) {
        for (uint32_t i = 0; i < w; ++i) {
            uint8_t& b = p[(off + i) / 8];
            const uint8_t m = static_cast<uint8_t>(1u << ((off + i) % 8));
            b = static_cast<uint8_t>(v >> i & 1 ? b | m : b & ~m);
        }
    }

    // NUMBER_SRGB: colour components gamma corrected, alpha linear (UNVERIFIED: blending in linear space as DX10)
    static double to_float(uint64_t bits, uint32_t w, uint32_t number, bool alpha = false) {
        switch (number) {
        case 0: return static_cast<double>(bits) / static_cast<double>((uint64_t{1} << w) - 1);
        case 6: {
            const double u = static_cast<double>(bits) / static_cast<double>((uint64_t{1} << w) - 1);
            return alpha ? u : sqi::srgb_to_linear(static_cast<float>(u));
        }
        case 1: {
            const int64_t v = static_cast<int64_t>(bits << (64 - w)) >> (64 - w);
            return std::max(-1.0, static_cast<double>(v) / static_cast<double>((uint64_t{1} << (w - 1)) - 1));
        }
        case 7:
            if (w == 10 || w == 11) return sqi::ufloat_value(static_cast<uint32_t>(bits), w - 5); // 10_11_11_FLOAT
            return w == 32 ? sqi::uf(static_cast<uint32_t>(bits)) : sqi::half_to_float(static_cast<uint32_t>(bits));
        default: return static_cast<double>(bits);
        }
    }

    // ROUND_MODE: ROUND_BY_HALF "add 1/2 lsb and then truncate", ROUND_TRUNCATE "truncate toward zero for float"
    static uint32_t float_to_half(double v, bool truncate) {
        const uint32_t sign = std::signbit(v) ? 0x8000u : 0u;
        if (std::isnan(v)) return sign | 0x7e00;
        const double a = std::fabs(v);
        if (std::isinf(a)) return sign | 0x7c00;
        if (a == 0) return sign;
        int e;
        std::frexp(a, &e);
        int32_t h = e + 14; // biased exponent of a in [2^(e-1), 2^e)
        if (h <= 0) return sign; // UNVERIFIED: denormal halves flush to zero
        const double q = std::ldexp(a, 11 - e); // [1024, 2048)
        uint32_t m = static_cast<uint32_t>(truncate ? std::floor(q) : std::floor(q + 0.5));
        if (m == 2048) m = 1024, ++h;
        if (h >= 31) return sign | 0x7c00;
        return sign | static_cast<uint32_t>(h) << 10 | (m - 1024);
    }

    // One component of a shader result in the number format of the target (R6xx registers NUMBER_TYPE, ROUND_MODE)
    uint64_t from_shader(uint32_t raw, double v, uint32_t w, uint32_t number, bool truncate, uint32_t n, bool alpha = false) {
        auto name = [n] { return "CB_COLOR" + std::to_string(n); };
        switch (number) {
        case 6: { // "always rounds color channels"; UNVERIFIED: the sRGB curve exactly, no table
            v = std::isnan(v) ? 0 : std::clamp(v, 0.0, 1.0);
            if (!alpha) v = v <= 0.0031308 ? v * 12.92 : 1.055 * std::pow(v, 1.0 / 2.4) - 0.055;
            v *= static_cast<double>((uint64_t{1} << w) - 1);
            return static_cast<uint64_t>(alpha && truncate ? std::floor(v) : std::floor(v + 0.5));
        }
        case 0: {
            v = std::isnan(v) ? 0 : std::clamp(v, 0.0, 1.0) * static_cast<double>((uint64_t{1} << w) - 1);
            return static_cast<uint64_t>(truncate ? std::floor(v) : std::floor(v + 0.5));
        }
        case 1: {
            const double m = static_cast<double>((uint64_t{1} << (w - 1)) - 1);
            v = std::isnan(v) ? 0 : std::clamp(v, -1.0, 1.0) * m;
            const int64_t q = static_cast<int64_t>(truncate ? std::floor(v) : std::floor(v + 0.5));
            return static_cast<uint64_t>(q) & ((uint64_t{1} << w) - 1);
        }
        case 4:
            if (w < 32 && raw >> w) fail(name() + ": UINT export " + std::to_string(raw) + " beyond its " + std::to_string(w) + " bits (undocumented)");
            return raw & ((uint64_t{1} << w) - 1);
        case 5: {
            const int32_t s = static_cast<int32_t>(raw);
            if (w < 32 && (s < -(1 << (w - 1)) || s >= (1 << (w - 1))))
                fail(name() + ": SINT export " + std::to_string(s) + " beyond its " + std::to_string(w) + " bits (undocumented)");
            return raw & ((uint64_t{1} << w) - 1);
        }
        default:
            if (w == 32) return sqi::fu(static_cast<float>(v));
            if (w == 16) return float_to_half(v, truncate);
            if (w == 10 || w == 11) return sqi::ufloat_bits(v, w - 5);
            fail(name() + ": float components of " + std::to_string(w) + " bits are not modelled");
            return 0;
        }
    }

    static double blend_factor(uint32_t f, int c, const double* s, const double* d, const double* k, const double* s1) {
        switch (f) {
        case 0: return 0;
        case 1: return 1;
        case 2: return s[c];
        case 3: return 1 - s[c];
        case 4: return s[3];
        case 5: return 1 - s[3];
        case 6: return d[3];
        case 7: return 1 - d[3];
        case 8: return d[c];
        case 9: return 1 - d[c];
        case 10: return c == 3 ? 1 : std::min(s[3], 1 - d[3]);
        case 13: return k[c];
        case 14: return 1 - k[c];
        case 15: return s1[c];
        case 16: return 1 - s1[c];
        case 17: return s1[3];
        case 18: return 1 - s1[3];
        case 19: return k[3];
        case 20: return 1 - k[3];
        default: return std::nan("");
        }
    }

    void cb_pixel(uint32_t n, int32_t x, int32_t y, const uint32_t* exp, uint32_t sample = 0, const uint32_t* exp1 = nullptr) {
        using namespace mm;
        const CbSurf& cs = cb_[n];
        if (!cs.ok) return; // COLOR_INVALID, no OUTPUTn_ENABLE or an error reported at the draw
        const uint32_t info = cs.info;
        const uint32_t smask = R(kCbShaderMask) >> (4 * n) & 15, tmask = R(kCbTargetMask) >> (4 * n) & 15;
        auto name = [n] { return "CB_COLOR" + std::to_string(n); };
        const Surf& s = cs.surf;
        if (x < 0 || y < 0 || static_cast<uint32_t>(x) >= s.pitch || static_cast<uint32_t>(y) >= s.height)
            return fail(name() + ": pixels beyond the surface of " + std::to_string(s.pitch) + "x" + std::to_string(s.height) +
                        " (CB_COLOR*_SIZE PITCH_TILE_MAX, SLICE_TILE_MAX)");
        const uint32_t eb = cs.ebpe;
        const uint64_t addr = surf_offset(s, static_cast<uint32_t>(x), static_cast<uint32_t>(y), view_slice(cs.slice_start, cs.slice_max)) +
                              uint64_t{sample} * eb;
        uint8_t* p = at(addr, eb);
        if (!p) return fail(name() + ": pixels outside VRAM");
        const sqi::Fmt& f = cs.fmt;
        const uint32_t number = f.flt ? 7 : info >> 12 & 7, swap = info >> 16 & 3, endian = info & 3;
        const bool integer = number == 4 || number == 5, flt = number == 7;
        const bool bypass = info >> 22 & 1, clamp = info >> 20 & 1, f32 = info >> 23 & 1, truncate = info >> 25 & 1;
        const uint32_t cc = R(kCbColorControl);
        // the CB reads the destination for blending, a ROP3 of D, kept components and destination colour keys
        const uint32_t rop3 = cc >> 16 & 0xff, ck0 = R(kCbClrcmpControl);
        bool reads = (cc >> (8 + n) & 1 && !bypass) || (rop3 & 0x55) != (rop3 >> 1 & 0x55) ||
                     ((ck0 >> 24 & 3) != 1 && (ck0 >> 8 & 7) > 1);
        for (uint32_t i = 0; i < cs.fmt.nch; ++i) reads |= !(tmask >> swap_src(cs.fmt.nch, swap, i) & 1);
        if (reads) cache_read(cbc_, "CB", 0, addr, eb);
        uint8_t old[16];
        std::memcpy(old, p, eb);
        sqi::byte_swap(old, eb, endian);
        // shader channels: masked by CB_SHADER_MASK, at 12 bits of mantissa without BLEND_FLOAT32
        uint32_t raw[4];
        double src[4], src1[4] = {0, 0, 0, 1};
        for (int c = 0; c < 4; ++c) {
            raw[c] = smask >> c & 1 ? exp[c] : (c == 3 ? (integer ? 1u : sqi::kOne) : 0u); // UNVERIFIED: integer 1 for alpha
            float v = sqi::uf(raw[c]);
            if (!integer && !f32) v = trunc12(v);
            src[c] = v;
            if (clamp) src[c] = std::clamp(src[c], number == 1 ? -1.0 : 0.0, 1.0);
            // the second source the same way, masked by the CB_SHADER_MASK bits of target 1 (UNVERIFIED: Mesa
            // r600_state.c:1528 sets them for the second export)
            float v1 = exp1 && R(kCbShaderMask) >> (4 + c) & 1 ? sqi::uf(exp1[c]) : static_cast<float>(src1[c]);
            if (!integer && !f32) v1 = trunc12(v1);
            src1[c] = clamp ? std::clamp<double>(v1, number == 1 ? -1.0 : 0.0, 1.0) : v1;
        }
        uint32_t off[4] = {}, bit = 0;
        for (uint32_t k = 0; k < f.nch; ++k) off[k] = bit, bit += f.w[k];
        if (cc >> (8 + n) & 1 && !bypass) {
            double dst[4] = {0, 0, 0, 1}, k[4];
            for (uint32_t i = 0; i < f.nch; ++i) dst[swap_src(f.nch, swap, i)] = to_float(get_bits(old, off[i], f.w[i]), f.w[i], number, swap_src(f.nch, swap, i) == 3);
            for (int c = 0; c < 4; ++c) k[c] = sqi::uf(R(kCbBlendRed + 4 * c));
            const uint32_t bc = R(cc >> 7 & 1 ? kCbBlend0Control + 4 * n : kCbBlendControl);
            if (bc >> 13 & 1) fail("CB_BLEND_CONTROL OPACITY_WEIGHT is not modelled");
            double out[4];
            for (int c = 0; c < 4; ++c) {
                const uint32_t sh = c == 3 && bc >> 29 & 1 ? 16 : 0;
                const uint32_t sf = bc >> sh & 31, fn = bc >> (sh + 5) & 7, df = bc >> (sh + 8) & 31;
                if ((sf >= 15 && sf <= 18) || (df >= 15 && df <= 18))
                    if (n || !exp1) return fail("SRC1 blend factor without colour export 1 to target 0");
                const double a = src[c] * blend_factor(sf, c, src, dst, k, src1), b = dst[c] * blend_factor(df, c, src, dst, k, src1);
                if (std::isnan(a) || std::isnan(b)) return fail("CB blend factor " + std::to_string(std::isnan(a) ? sf : df) + " is not modelled");
                switch (fn) {
                case 0: out[c] = a + b; break;
                case 1: out[c] = a - b; break;
                case 2: out[c] = std::min(src[c], dst[c]); break;
                case 3: out[c] = std::max(src[c], dst[c]); break;
                case 4: out[c] = b - a; break;
                default: return fail("CB blend function " + std::to_string(fn));
                }
            }
            std::copy(out, out + 4, src);
        }
        uint8_t px[16];
        std::memcpy(px, old, eb);
        for (uint32_t i = 0; i < f.nch; ++i) {
            const uint32_t c = swap_src(f.nch, swap, i);
            put_bits(px, off[i], f.w[i], from_shader(raw[c], src[c], f.w[i], flt ? 7 : number, truncate, n, c == 3));
        }
        const uint32_t rop = cc >> 16 & 0xff;
        uint64_t key_src = 0, key_dst = 0;
        if (eb <= 4) key_src = get_bits(px, 0, eb * 8), key_dst = get_bits(old, 0, eb * 8);
        if (rop != 0xcc) {
            if ((rop >> 4) != (rop & 15) && ((rop >> 2) & 0x33) != (rop & 0x33))
                return fail("ROP3 " + sqi::hex(rop) + " uses source and brush (emulated in software, R6xx registers)");
            if (f32) fail("ROP3 must be 0xcc with BLEND_FLOAT32");
            for (uint32_t b = 0; b < eb * 8; ++b) {
                const uint32_t sb = px[b / 8] >> (b % 8) & 1, db = old[b / 8] >> (b % 8) & 1;
                const uint32_t r = rop >> (sb << 2 | sb << 1 | db) & 1;
                px[b / 8] = static_cast<uint8_t>((px[b / 8] & ~(1u << (b % 8))) | r << (b % 8));
            }
        }
        // CB_CLRCMP_CONTROL color keying of the pre-ROP source and the destination
        const uint32_t ck = R(kCbClrcmpControl), msk = R(kCbClrcmpMsk);
        auto keep = [&](uint32_t fn, uint64_t v, uint32_t ref) {
            switch (fn) {
            case 0: return true;
            case 1: return false;
            case 4: return (v & msk) != (ref & msk);
            case 5: return (v & msk) == (ref & msk);
            default: fail("CB_CLRCMP function " + std::to_string(fn) + " is reserved"); return true;
            }
        };
        const uint32_t sel = ck >> 24 & 3;
        if (sel == 3) fail("CB_CLRCMP_CONTROL CLRCMP_FCN_SEL 3 is reserved");
        if ((sel == 1 || sel == 2) && (ck & 7) > 1 && eb > 4) fail("source color keying with pixels over 32 bits");
        const bool ks = keep(ck & 7, key_src, R(kCbClrcmpSrc)), kd = keep(ck >> 8 & 7, key_dst, R(kCbClrcmpDst));
        if (!(sel == 0 ? kd : sel == 1 ? ks : ks && kd)) return;
        for (uint32_t i = 0; i < f.nch; ++i)
            if (!(tmask >> swap_src(f.nch, swap, i) & 1)) put_bits(px, off[i], f.w[i], get_bits(old, off[i], f.w[i]));
        sqi::byte_swap(px, eb, endian);
        std::memcpy(p, px, eb);
        cache_wrote(0, addr, eb, s.array_mode >= k1DTiledThin1 ? 1 : 0);
    }

    // --- DB ---

    struct DbSurf {
        Surf surf; // elements of all samples of a pixel
        uint32_t format = 0, ebpe = 0;
        uint32_t slice_start = 0, slice_max = 0; // DB_DEPTH_VIEW
        bool ok = false, stencil = false;
        bool copy = false; // DB_RENDER_CONTROL DEPTH_COPY: the surface's words go to CB_COLOR0
        bool sref = false; // DB_SHADER_CONTROL STENCIL_REF_EXPORT_ENABLE: the reference from green of the Z export
    } db_;

    // DB_DEPTH_* and DB_SHADER_CONTROL of the R6xx registers, checked at each draw
    void db_surface() {
        using namespace mm;
        db_ = DbSurf{};
        const uint32_t dc = R(kDbDepthControl), info = R(kDbDepthInfo), sc = R(kDbShaderControl);
        const uint32_t format = info & 7, mode = info >> 15 & 0xf;
        // the Z export of SQ_PGM_EXPORTS_PS carries depth, the alpha of COVERAGE_TO_MASK or both (UNVERIFIED for
        // coverage alone: Mesa r600_state.c:2542)
        if (((sc & 1) || (sc >> 7 & 1)) != (R(kSqPgmExportsPs) & 1))
            fail("DB_SHADER_CONTROL Z_EXPORT_ENABLE and COVERAGE_TO_MASK_ENABLE do not match the Z export of SQ_PGM_EXPORTS_PS");
        if (sc >> 7 & 1 && !(R(kDbAlphaToMask) & 1)) fail("DB_SHADER_CONTROL COVERAGE_TO_MASK_ENABLE without DB_ALPHA_TO_MASK");
        if (sc >> 8 & 1) fail("DB_SHADER_CONTROL MASK_EXPORT_ENABLE is not modelled");
        if (sc >> 1 & 1 && !(sc & 1)) fail("DB_SHADER_CONTROL STENCIL_REF_EXPORT_ENABLE without the Z export it rides on");
        if (dc & 4 && !(dc & 2)) fail("DB_DEPTH_CONTROL Z_WRITE_ENABLE without Z_ENABLE: the documents leave open whether Z is written");
        const uint32_t rc = R(kDbRenderControl);
        if (rc & 3) fail("DB_RENDER_CONTROL depth and stencil clears are not modelled");
        const bool copy = rc & 0xc;
        if (copy && !format) return fail("DB_RENDER_CONTROL DEPTH_COPY without a depth surface");
        if (!format || (!(dc & 3) && !copy)) return; // DEPTH_INVALID: tests disabled (DB_DEPTH_CONTROL)
        // Z_ORDER is a "preference": undocumented whether the DB falls back to late Z for shader depth or kills
        if ((sc & 1 || sc >> 6 & 1) && sc >> 4 & 3)
            fail("DB_SHADER_CONTROL Z_ORDER other than LATE_Z with Z_EXPORT_ENABLE or KILL_ENABLE (early Z of the documents)");
        if (copy) {
            // UNVERIFIED: the copy of each covered pixel's words, depth in the CB format's first channel and stencil
            // in its second (R6xx registers: "CB must be programmed to the desired destination format")
            if (dc & 4 || (dc & 1 && R(kDbStencilRefMask) >> 16 & 0xff && dc >> 17 & 7))
                fail("DEPTH_COPY with Z or stencil writes is not modelled");
            if ((rc >> 2 & 1) != 1 || (rc >> 3 & 1) != (format == 3 || format == 7 ? 1u : 0u))
                fail("DB_RENDER_CONTROL DEPTH_COPY and STENCIL_COPY other than both with stencil or depth alone are not modelled");
        }
        const uint32_t at = R(kSxAlphaTestControl);
        if (at & 8 && !(at >> 8 & 1) && (sc >> 4 & 3) && dc & 5)
            fail("alpha test with DB_SHADER_CONTROL Z_ORDER other than LATE_Z (UNVERIFIED: mesa r600_state.c:2876 lockups)");
        if (format == 4 || format == 5) return fail("DB_DEPTH_INFO FORMAT " + std::to_string(format) + " is not modelled");
        if (0xa88bu >> mode & 1) return fail("DB_DEPTH_INFO ARRAY_MODE " + std::to_string(mode) + ": the DB does not support it (R6xx registers)");
        if (mode != k1DTiledThin1 && mode != k2DTiledThin1) return fail("DB_DEPTH_INFO ARRAY_MODE " + std::to_string(mode) + " is not modelled");
        if (info >> 25 & 1) return fail("DB_DEPTH_INFO TILE_SURFACE_ENABLE (HTILE) is not modelled");
        if (info >> 26 & 1) return fail("DB_DEPTH_INFO TILE_COMPACT is not modelled");
        const uint32_t size = R(kDbDepthSize), dv = R(kDbDepthView);
        Surf& s = db_.surf;
        // UNVERIFIED: past SLICE_MAX the DB takes SLICE_START as the CB does (R6xx registers say it for the CB only)
        db_.slice_start = dv & 0x7ff, db_.slice_max = dv >> 13 & 0x7ff, s.slices = db_.slice_max + 1;
        if (db_.slice_start > db_.slice_max) return fail("DB_DEPTH_VIEW SLICE_START beyond SLICE_MAX");
        s.base = uint64_t{R(kDbDepthBase)} << 8, s.array_mode = mode, s.tile_type = 1;
        s.pitch = ((size & 0x3ff) + 1) * 8;
        // SLICE_TILE_MAX may exceed the slice "to be able to rotate the tile pattern" (R6xx registers DB_DEPTH_SIZE)
        s.height = static_cast<uint32_t>((uint64_t{size >> 10 & 0xfffff} + 1) * 64 / s.pitch);
        s.height &= ~(s.array_mode == k2DTiledThin1 ? 8 * tiling().pipes - 1 : 7u);
        db_.ebpe = format == 1 ? 2 : format == 7 ? 8 : 4, s.bpe = db_.ebpe * ms_.n, s.t = tiling();
        if (ms_.n > 1 && mode != k2DTiledThin1) return fail("DB: multisampled surfaces are 2D tiled (UNVERIFIED: libdrm radeon_surface.c:411)");
        std::string why;
        if (!surf_check(s, why)) return fail("DB: " + why);
        db_.format = format, db_.stencil = format == 3 || format == 7, db_.ok = (dc & 3) != 0, db_.copy = copy;
        db_.sref = sc >> 1 & 1;
    }

    // DEPTH_COPY: the DB word of the pixel into CB_COLOR0 of the matching format (COLOR_16, COLOR_8_24, COLOR_32_FLOAT)
    void db_copy(int32_t x, int32_t y) {
        using namespace mm;
        const Surf& s = db_.surf;
        const CbSurf& cs = cb_[0];
        if (!cs.ok) return fail("DEPTH_COPY without CB_COLOR0");
        const uint32_t cf = cs.info >> 2 & 0x3f;
        const uint32_t want = db_.format == 1 ? 5u : db_.format == 3 ? 17u : db_.format == 7 ? 28u : 14u;
        if (cf != want || cs.surf.bpe != s.bpe) return fail("DEPTH_COPY into CB_COLOR0 FORMAT " + std::to_string(cf) + " is not modelled");
        if ((R(kCbShaderMask) & 15) != 15 || (R(kCbTargetMask) & 15) != 15 || R(kCbColorControl) >> 16 != 0xcc || R(kCbColorControl) >> 8 & 1)
            return fail("DEPTH_COPY with CB masks, blending or ROP3 is not modelled");
        if (x < 0 || y < 0 || static_cast<uint32_t>(x) >= s.pitch || static_cast<uint32_t>(y) >= s.height ||
            static_cast<uint32_t>(x) >= cs.surf.pitch || static_cast<uint32_t>(y) >= cs.surf.height)
            return fail("DEPTH_COPY: pixels beyond the surfaces");
        const uint64_t from = surf_offset(s, static_cast<uint32_t>(x), static_cast<uint32_t>(y), view_slice(db_.slice_start, db_.slice_max));
        const uint64_t to = surf_offset(cs.surf, static_cast<uint32_t>(x), static_cast<uint32_t>(y), view_slice(cs.slice_start, cs.slice_max));
        uint8_t *p = at(from, s.bpe), *q = at(to, s.bpe);
        if (!p || !q) return fail("DEPTH_COPY: pixels outside VRAM");
        cache_read(dbc_, "DB", 1, from, s.bpe);
        std::memcpy(q, p, s.bpe);
        cache_wrote(0, to, s.bpe, cs.surf.array_mode >= k1DTiledThin1 ? 1 : 0);
    }

    // Late Z after the SX alpha test (R6xx registers DB_DEPTH_CONTROL, DB_STENCILREFMASK); false drops the pixel
    bool db_test(int32_t x, int32_t y, const Out& o, uint32_t sample = 0) {
        using namespace mm;
        const Surf& s = db_.surf;
        if (x < 0 || y < 0 || static_cast<uint32_t>(x) >= s.pitch || static_cast<uint32_t>(y) >= s.height)
            return fail("DB: pixels beyond the surface of " + std::to_string(s.pitch) + "x" + std::to_string(s.height) +
                        " (DB_DEPTH_SIZE)"), false;
        const uint32_t eb = db_.ebpe;
        const uint64_t addr = surf_offset(s, static_cast<uint32_t>(x), static_cast<uint32_t>(y), view_slice(db_.slice_start, db_.slice_max)) +
                              uint64_t{sample} * eb;
        uint8_t* p = at(addr, eb);
        if (!p) return fail("DB: pixels outside VRAM"), false;
        cache_read(dbc_, "DB", 1, addr, eb);
        const uint32_t dc = R(kDbDepthControl);
        const bool flt = db_.format == 6 || db_.format == 7, wide = db_.format == 7;
        const uint32_t old = eb == 2 ? abi::rd_le16(p) : abi::rd_le32(p);
        // UNVERIFIED: DEPTH_8_24 holds depth in bits 23:0 and stencil in 31:24, as CB COLOR_8_24 names it;
        // DEPTH_X24_8_32_FLOAT the float in the first word and stencil in bits 7:0 of the second (COLOR_X24_8_32_FLOAT)
        const uint32_t zmax = db_.format == 1 ? 0xffffu : 0xffffffu;
        const uint32_t oz = flt ? old : old & zmax, os = wide ? p[4] : db_.stencil ? old >> 24 : 0;
        double z = o.depth ? sqi::uf(o.z) : o.zs[sample];
        if (!(R(kDbRenderOverride) >> 16 & 1)) // DISABLE_VIEWPORT_CLAMP
            z = std::max<double>(sqi::uf(R(kPaScVportZmin0)), std::min<double>(z, sqi::uf(R(kPaScVportZmax0))));
        uint32_t nz = oz;
        bool zpass = true;
        if (dc & 2) {
            if (flt) {
                nz = sqi::fu(static_cast<float>(z));
                zpass = compare(dc >> 4, static_cast<float>(z), sqi::uf(oz));
            } else {
                // the fp32 depth rounded to nearest (UNVERIFIED: the interpolated Z is fp32 as the shader sees it)
                nz = static_cast<uint32_t>(std::lround(double{static_cast<float>(std::clamp(z, 0.0, 1.0))} * zmax));
                zpass = compare(dc >> 4, nz, oz);
            }
        }
        bool spass = true;
        uint32_t ns = os;
        const bool sen = dc & 1 && db_.stencil;
        const bool back = !o.front && dc >> 7 & 1; // BACKFACE_ENABLE
        const uint32_t rm = R(back ? kDbStencilRefMaskBf : kDbStencilRefMask);
        if (sen) {
            // UNVERIFIED: the low 8 bits of the exported integer
            const uint32_t ref = db_.sref ? o.sref & 255 : rm & 255, mask = rm >> 8 & 255, wm = rm >> 16 & 255, sh = back ? 20 : 8;
            spass = compare(dc >> sh, ref & mask, os & mask);
            uint32_t v = os;
            switch (dc >> (sh + (!spass ? 3 : !zpass ? 9 : 6)) & 7) {
            case 0: break;
            case 1: v = 0; break;
            case 2: v = ref; break;
            case 3: v = os < 255 ? os + 1 : 255; break;
            case 4: v = os ? os - 1 : 0; break;
            case 5: v = ~os & 255; break;
            case 6: v = (os + 1) & 255; break;
            default: v = (os - 1) & 255; break;
            }
            ns = (os & ~wm) | (v & wm);
        }
        // UNVERIFIED: a stencil fail keeps Z, as in GL and D3D
        const bool zw = dc & 2 && dc & 4 && zpass && spass, sw = sen && rm >> 16 & 255;
        if (zw || sw) {
            const uint32_t z2 = zw ? nz : oz;
            if (eb == 2) {
                abi::wr_le16(p, static_cast<uint16_t>(z2));
            } else if (wide) {
                abi::wr_le32(p, z2), p[4] = static_cast<uint8_t>(ns);
            } else {
                abi::wr_le32(p, flt ? z2 : z2 | (db_.stencil ? ns : old >> 24) << 24);
            }
            cache_wrote(1, addr, eb, 2);
        }
        return zpass && spass;
    }

    // --- indexed draws, primitive assembly, clipping, points and lines ---

    uint32_t index_swap_ = 0; // INDEX_TYPE SWAP_MODE (VGT_DMA_INDEX_TYPE 3:2)

    // PA_CL_CLIP_CNTL and PA_CL_VS_OUT_CNTL of the draw (R6xx registers)
    struct ClipState {
        bool off = true, dx = false, linear = false; // CLIP_DISABLE, DX_CLIP_SPACE_DEF, DX_LINEAR_ATTR_CLIP_ENA
        uint32_t ucp_mode = 0;                       // PS_UCP_MODE
        double clip[2] = {1, 1}, disc[2] = {1, 1};   // PA_CL_GB_HORZ/VERT_CLIP_ADJ and _DISC_ADJ
        float ucp[6][4] = {};
        std::vector<uint8_t> clip_planes, cull_planes, point_planes;
        uint32_t linear_params = 0;              // VS parameters the PS interpolates without perspective
        uint8_t slot[4] = {0, 0xff, 0xff, 0xff}; // POS export 60 + k: 0 position, 1 misc, 2 ccdist0, 3 ccdist1
        uint8_t need = 0;                        // the misc and ccdist vectors each vertex must export
    } cl_;

    // Plane ids: 0-3 x/y at the clip guard band, 4 near, 5 far, 6-11 UCP, 12-19 clip/cull distances, 20 W > 0,
    // 21-24 x/y at the discard guard band
    static constexpr uint8_t kPlaneW = 20, kPlaneDisc = 21;

    struct PrimCtx {
        enum Kind : uint8_t { kTri, kLine, kPoint } kind = kTri;
        int64_t x = 0, y = 0, rx = 0, ry = 0; // point centre and half sizes in 1/256 pixel
    } prim_;

    // VGT_DRAW_INITIATOR (R6xx registers): SOURCE_SELECT 1:0 (0 DMA, 1 immediate, 2 auto), MAJOR_MODE 3:2,
    // SPRITE_EN 4, NOT_EOP 5, USE_OPAQUE 6
    bool draw_start(uint32_t init, uint32_t source, const char* name) {
        using namespace mm;
        ++count.draws;
        drawn_ = true, vgt_flushed_ = false;
        check_base_updates("a draw");
        if ((init & 3) != source) return fail(std::string(name) + " SOURCE_SELECT " + std::to_string(init & 3)), false;
        if (init & 0x1c) return fail("DRAW_INITIATOR MAJOR_MODE 1 and SPRITE_EN are not modelled"), false;
        if (!index_type_ || !instances_)
            fail("draw before INDEX_TYPE and NUM_INSTANCES (3D guide 5.3.2.2, 5.3.2.6)");
        const uint32_t gs = R(kVgtGsMode);
        if ((gs & 3) == 2) return fail("VGT_GS_MODE scenario B is not modelled"), false;
        if ((gs & 3) == 1 && gs >> 2) return fail("VGT_GS_MODE scenario A with more than the primitive id is not modelled"), false;
        if ((gs & 3) == 3 && gs >> 2 & 1) return fail("VGT_GS_MODE ES_PASSTHRU is not modelled"), false;
        if ((gs & 3) && rings_changed_)
            return fail("GS ring registers changed without a VGT_FLUSH event before the draw (R6xx registers "
                        "VGT_EVENT_INITIATOR 36: \"used when GS ring buffer sizes are changed\")"), false;
        return true;
    }

    // DRAW_INDEX (3D guide 5.3.2.3): INDEX_BASE_LO [31:1], INDEX_BASE_HI [7:0], INDEX_COUNT, DRAW_INITIATOR
    void draw_index(const std::vector<uint32_t>& b) {
        if (!draw_start(b[3], 0, "DRAW_INDEX")) return;
        std::vector<uint32_t> idx;
        if (fetch_indices(b[0] | uint64_t{b[1] & 0xff} << 32, b[2], idx)) draw_prims(idx, true);
    }

    // DRAW_INDEX_IMMD (3D guide 5.3.2.5): INDEX_COUNT, DRAW_INITIATOR, then [indx16 #1 | indx16 #0] or [indx32]
    void draw_index_immd(const std::vector<uint32_t>& b) {
        if (!draw_start(b[1], 1, "DRAW_INDEX_IMMD") || !index_size_ok()) return;
        const bool i32 = R(mm::kVgtIndexType) & 1;
        const uint64_t n = b[0], words = i32 ? n : (n + 1) / 2;
        if (b.size() != words + 2)
            return fail("DRAW_INDEX_IMMD with " + std::to_string(b.size() - 2) + " index words, INDEX_COUNT " +
                        std::to_string(n) + " needs " + std::to_string(words));
        // UNVERIFIED: SWAP_MODE applies to the DMA only ("DMA Swap mode", VGT_DMA_INDEX_TYPE)
        std::vector<uint32_t> idx(n);
        for (uint64_t i = 0; i < n; ++i) idx[i] = i32 ? b[2 + i] : b[2 + i / 2] >> (16 * (i & 1)) & 0xffff;
        draw_prims(idx, true);
    }

    // VGT_INDEX_TYPE INDEX_TYPE 1:0: 0 16 bits, 1 32 bits
    bool index_size_ok() {
        if ((R(mm::kVgtIndexType) & 3) < 2) return true;
        return fail("VGT_INDEX_TYPE " + std::to_string(R(mm::kVgtIndexType) & 3) + " is reserved"), false;
    }

    // Indices of the VGT DMA, byte swapped per dword (VGT_DMA_INDEX_TYPE SWAP_MODE)
    bool fetch_indices(uint64_t base, uint32_t n, std::vector<uint32_t>& out) {
        if (!index_size_ok()) return false;
        if (base & 1) return fail("DRAW_INDEX base " + sqi::hex(base) + " is not 16-bit aligned (VGT_DMA_BASE)"), false;
        const uint32_t size = R(mm::kVgtIndexType) & 1 ? 4 : 2;
        const uint64_t lo = base & ~uint64_t{3}, hi = (base + uint64_t{n} * size + 3) & ~uint64_t{3};
        const uint8_t* p = at(lo, hi - lo);
        if (!p) return fail("DRAW_INDEX indices at " + sqi::hex(base) + " outside VRAM"), false;
        vgt_read(lo, hi - lo);
        std::vector<uint8_t> buf(p, p + (hi - lo));
        for (size_t i = 0; i < buf.size(); i += 4) {
            uint32_t v = abi::rd_le32(&buf[i]);
            switch (index_swap_) {
            case 1: v = (v & 0x00ff00ffu) << 8 | (v >> 8 & 0x00ff00ffu); break; // 0xAABBCCDD -> 0xBBAADDCC
            case 2: v = __builtin_bswap32(v); break;                            // 0xAABBCCDD -> 0xDDCCBBAA
            case 3: v = v << 16 | v >> 16; break;                               // 0xAABBCCDD -> 0xCCDDAABB
            }
            abi::wr_le32(&buf[i], v);
        }
        out.resize(n);
        for (uint32_t i = 0; i < n; ++i) {
            const uint8_t* q = &buf[base - lo + uint64_t{i} * size];
            out[i] = size == 4 ? abi::rd_le32(q) : abi::rd_le16(q);
        }
        return true;
    }

    // The documents name no cache for the VGT DMA (3D guide 2.1.1, 2.3.1) and SURFACE_SYNC has no VGT action:
    // an uncached read, which sees memory but no CB/DB data still in their caches
    void vgt_read(uint64_t addr, uint64_t bytes) {
        const uint64_t a = addr - mc_base_;
        for (uint64_t l = a / kLine; l * kLine < a + bytes; ++l) {
            const uint64_t from = std::max(a, l * kLine) - l * kLine, to = std::min(a + bytes, (l + 1) * kLine) - l * kLine;
            const uint64_t used = (to - from == 64 ? ~uint64_t{0} : ((uint64_t{1} << (to - from)) - 1)) << from;
            for (int u = 0; u < 3; ++u)
                if (dirty_[u][l] & used)
                    fail("VGT index read of " + sqi::hex(mc_base_ + l * kLine) + " that the " + kUnit[u] +
                         " wrote, without a SURFACE_SYNC or cache flush event flushing it");
        }
    }

    // raw: indices as the VGT reads them; from_ib: restart indices apply (VGT_MULTI_PRIM_IB_RESET_INDX "matches an
    // index in the IB")
    void draw_prims(const std::vector<uint32_t>& raw, bool from_ib) {
        using namespace mm;
        const uint32_t prim = R(kVgtPrimitiveType) & 0x3f;
        if (!prim) return; // DI_PT_NONE: no draw trigger
        if (!prim_modelled(prim)) return;
        const bool so = R(kVgtStrmoutEn) & 1, kill = R(kSxMisc) & 1; // MULTIPASS: kill all primitives
        if (kill && !so) return;
        if (so) so_stale_ = true;
        if (R(kPaClClipCntl) >> 22 & 1) { // UNVERIFIED: mesa r600_state.c:515 DX_RASTERIZATION_KILL, R700 only
            if (r700()) return;
            fail("PA_CL_CLIP_CNTL bit 22 is not an R6xx field");
        }
        if (!(R(kDbRenderControl) >> 11 & 1)) zpass_check();
        if (chip_ == Chip::kR600 && R(kCbColorControl) >> 7 & 1)
            fail("CB_COLOR_CONTROL PER_MRT_BLEND: the R600 has no per-target blending (UNVERIFIED: mesa r600_state.c:330, 412)");
        if (!kill) {
            ms_setup();
            for (uint32_t t = 0; t < 8; ++t) cb_surface(t, cb_[t]);
            db_surface();
            ms_compression();
        }
        pa_setup();
        // VGT_MULTI_PRIM_IB_RESET_EN RESET_EN 0; the PA_SU_SC_MODE_CNTL MULTI_PRIM_IB_ENA copy is not needed
        // (UNVERIFIED: mesa r600_state_common.c:3031 programs only the VGT registers)
        const bool restart = from_ib && R(kVgtMultiPrimIbResetEn) & 1;
        const uint32_t reset = R(kVgtMultiPrimIbResetIndx), offset = R(kVgtIndxOffset);
        const uint32_t lo = R(kVgtMinVtxIndx), hi = R(kVgtMaxVtxIndx);
        std::vector<uint32_t> ids;
        std::vector<size_t> ends; // end of each primitive set in ids
        ids.reserve(raw.size());
        for (uint32_t r : raw) {
            // UNVERIFIED: a 16-bit index matches the zero-extended RESET_INDX
            if (restart && r == reset) {
                ends.push_back(ids.size());
                continue;
            }
            // offset, then the clamp (VGT_INDX_OFFSET, VGT_MIN/MAX_VTX_INDX)
            ids.push_back(std::min(std::max(r + offset, lo), hi));
        }
        ends.push_back(ids.size());
        const uint32_t scenario = R(kVgtGsMode) & 3;
        // PA_SC_LINE_STIPPLE AUTO_RESET_CNTL 2: the counter restarts with the packet (UNVERIFIED with restarts,
        // instances and GS strips, which the documents leave open)
        stip_count_ = 0;
        if (R(kPaScModeCntl) >> 2 & 1) {
            if (ends.size() > 1 && (R(kPaScLineStipple) >> 29 & 3) == 2) fail("line stipple across primitive restarts is not modelled");
            if (num_instances_ > 1 && (R(kPaScLineStipple) >> 29 & 3) == 2) fail("line stipple of several instances is not modelled");
            if (scenario == 3) fail("line stipple after a GS is not modelled");
        }
        const bool gs = scenario == 3, vs_pid = scenario == 1;
        if (vs_pid && (!(R(kVgtPrimitiveIdEn) & 1) || !(R(kVgtReuseOff) & 1)))
            return fail("GS_SCENARIO_A is modelled only for the primitive id, with VGT_PRIMITIVEID_EN and VGT_REUSE_OFF");
        // Scenario A: R0.z of a vertex is the id of the primitive it provokes, counted per instance across
        // restarts as the software does (UNVERIFIED: Mesa sfn_shader_vs.cpp:524; other vertices hold a marker)
        std::vector<uint32_t> pid;
        if (vs_pid) {
            pid.assign(ids.size(), 0xdead0000u);
            std::vector<Vtx> none(ids.size());
            pid_out_ = &pid, pid_next_ = 0;
            size_t first = 0;
            for (size_t e : ends) assemble(prim, none, first, e), first = e;
            pid_out_ = nullptr;
        }
        for (uint32_t inst = 0; inst < num_instances_; ++inst) {
            if (gs) {
                if (!kill || so) geometry(prim, ids, ends, inst, so, kill);
                continue;
            }
            std::vector<Vtx> v(ids.size());
            run_vs(v, inst, ids, vs_pid ? pid.data() : nullptr);
            if (so) {
                size_t first = 0;
                for (size_t e : ends) stream_out(prim, v, first, e), first = e;
            }
            if (kill) continue;
            for (const Vtx& x : v)
                if ((x.pos_got & cl_.need) != cl_.need) {
                    fail("VS did not export every position vector that PA_CL_VS_OUT_CNTL VS_OUT_*_VEC_ENA enables");
                    break;
                }
            size_t first = 0;
            for (size_t e : ends) assemble(prim, v, first, e), first = e;
        }
    }

    // --- geometry shaders (scenario G) ---

    // The input primitives of a GS: positions in ids. UNVERIFIED order: odd strip triangles i + 1, i, i + 2 and fans
    // 0, i + 1, i + 2, as the software pipe feeds its GS with the last vertex provoking, which the driver requires;
    // adjacency lists and line strips with adjacency in vertex order (GL 3.2 tables 2.3, 2.4). The primitive id
    // counts the primitives of an instance across restarts, as there
    bool gs_prims(uint32_t prim, size_t first, size_t end, std::vector<std::array<size_t, 6>>& out, uint32_t& nv) {
        const size_t n = end - first;
        switch (prim) {
        case 1: nv = 1; for (size_t i = 0; i < n; ++i) out.push_back({first + i}); break;
        case 2: nv = 2; for (size_t i = 0; i + 2 <= n; i += 2) out.push_back({first + i, first + i + 1}); break;
        case 3: nv = 2; for (size_t i = 0; i + 2 <= n; ++i) out.push_back({first + i, first + i + 1}); break;
        case 4: nv = 3; for (size_t i = 0; i + 3 <= n; i += 3) out.push_back({first + i, first + i + 1, first + i + 2}); break;
        case 5: nv = 3; for (size_t i = 1; i + 2 <= n; ++i) out.push_back({first, first + i, first + i + 1}); break;
        case 6:
            nv = 3;
            for (size_t i = 0; i + 3 <= n; ++i)
                out.push_back({first + (i & 1 ? i + 1 : i), first + (i & 1 ? i : i + 1), first + i + 2});
            break;
        case 10: nv = 4; for (size_t i = 0; i + 4 <= n; i += 4) out.push_back({first + i, first + i + 1, first + i + 2, first + i + 3}); break;
        case 11: nv = 4; for (size_t i = 0; i + 4 <= n; ++i) out.push_back({first + i, first + i + 1, first + i + 2, first + i + 3}); break;
        case 12:
            nv = 6;
            for (size_t i = 0; i + 6 <= n; i += 6)
                out.push_back({first + i, first + i + 1, first + i + 2, first + i + 3, first + i + 4, first + i + 5});
            break;
        default: return fail("VGT primitive type " + std::to_string(prim) + " with a geometry shader is not modelled"), false;
        }
        return true;
    }

    // ES of every vertex of each input primitive into the ESGS ring, the GS of each primitive into the GSVS ring, the
    // copy shader (VS) of every vertex it emitted, strips of VGT_GS_OUT_PRIM_TYPE. Batches as many primitives as both
    // rings hold. UNVERIFIED thread inputs: GS R0.xyw R1.xyz the ESGS dword offsets of the vertices, R0.z the
    // primitive id (Mesa sfn_shader_gs.cpp:133); copy shader R0.x the GSVS dword offset (Mesa r600_shader.c:727)
    void geometry(uint32_t prim, const std::vector<uint32_t>& ids, const std::vector<size_t>& ends, uint32_t inst, bool so,
                  bool kill) {
        using namespace mm;
        std::vector<std::array<size_t, 6>> prims;
        uint32_t nv = 0;
        size_t first = 0;
        for (size_t e : ends) {
            if (!gs_prims(prim, first, e, prims, nv)) return;
            first = e;
        }
        const uint64_t es_base = uint64_t{R(kSqEsgsRingBase)} << 8, es_bytes = uint64_t{R(kSqEsgsRingSize)} << 8;
        const uint64_t gs_base = uint64_t{R(kSqGsvsRingBase)} << 8, gs_bytes = uint64_t{R(kSqGsvsRingSize)} << 8;
        const uint32_t es_item = R(kSqEsgsRingItemsize) & 0x7fff, gs_item = R(kSqGsvsRingItemsize) & 0x7fff;
        const uint32_t vert_item = R(kSqGsVertItemsize) & 0x7fff, out_prim = R(kVgtGsOutPrimType) & 0x3f;
        if (!es_bytes || !gs_bytes) return fail("GS draw without an ESGS or GSVS ring (SQ_*_RING_SIZE 0 disables)");
        if (!at(es_base, es_bytes) || !at(gs_base, gs_bytes)) return fail("GS ring outside VRAM");
        if (!es_item || !gs_item || !vert_item || vert_item > gs_item)
            return fail("SQ_ESGS_RING_ITEMSIZE, SQ_GSVS_RING_ITEMSIZE " + std::to_string(gs_item) + " or SQ_GS_VERT_ITEMSIZE " +
                        std::to_string(vert_item) + " is 0, or a vertex exceeds the GS item");
        // UNVERIFIED: R6xx before the RS780 need GSVS items in whole cache lines (Mesa r600_state.c:2722)
        const uint32_t align = chip_ == Chip::kRv610 ? 32 : chip_ < Chip::kRs780 ? 16 : 1;
        if (gs_item % align) fail("SQ_GSVS_RING_ITEMSIZE " + std::to_string(gs_item) + " not a multiple of " + std::to_string(align));
        if (out_prim > 2) return fail("VGT_GS_OUT_PRIM_TYPE " + std::to_string(out_prim) + " is reserved");
        uint32_t max_out = 1024u >> (R(kVgtGsMode) >> 3 & 3); // CUT_MODE
        if (r700()) {
            const uint32_t m = R(kVgtGsMaxVertOut) & 0x7ff;
            if (m > max_out) fail("VGT_GS_MAX_VERT_OUT " + std::to_string(m) + " beyond the CUT_MODE limit " + std::to_string(max_out));
            max_out = std::min(m, max_out);
        }
        const bool primid = R(kVgtPrimitiveIdEn) & 1;
        const uint64_t es_cap = es_bytes / 4 / es_item, gs_cap = gs_bytes / 4 / gs_item;
        const size_t batch = static_cast<size_t>(std::min<uint64_t>(es_cap / nv, gs_cap));
        if (!batch) return fail("GS rings too small for one primitive");
        // the rings stay coherent with the VC across the batches of a draw, which no command can invalidate between
        // (UNVERIFIED: Mesa has nothing for it)
        auto ring_put = [&](uint64_t base, uint64_t dword, const uint32_t* v, uint32_t mask) {
            for (uint32_t c = 0; c < 4; ++c)
                if (mask >> c & 1) abi::wr_le32(at(base + (dword + c) * 4, 4), v[c]);
            const uint64_t l = (base + dword * 4 - mc_base_) / kLine;
            if (auto it = vc_.find(l); it != vc_.end())
                std::copy(vram.data() + l * kLine, vram.data() + (l + 1) * kLine, it->second.begin());
        };
        const uint32_t wave = chip_info(chip_).wave;
        for (size_t p0 = 0; p0 < prims.size(); p0 += batch) {
            const size_t np = std::min(batch, prims.size() - p0);
            // ES: item k = primitive * nv + vertex
            Stage es = stage(kHwEs);
            std::vector<uint32_t> es_ids(np * nv);
            for (size_t j = 0; j < np; ++j)
                for (uint32_t k = 0; k < nv; ++k) es_ids[j * nv + k] = ids[prims[p0 + j][k]];
            Lanes l;
            for (size_t f = 0; f < es_ids.size(); f += wave) {
                const uint32_t n = static_cast<uint32_t>(std::min<size_t>(wave, es_ids.size() - f));
                l.resize(n);
                for (uint32_t i = 0; i < n; ++i) l.reg(i, 0)[0] = es_ids[f + i], l.reg(i, 0)[3] = inst;
                es.ring = [&](uint32_t dword, uint32_t lane, const uint32_t v[4], uint32_t mask) {
                    if (dword + 4 > es_item) return fail("ES ring write at dword " + std::to_string(dword) + " beyond SQ_ESGS_RING_ITEMSIZE " + std::to_string(es_item));
                    ring_put(es_base, (f + lane) * uint64_t{es_item} + dword, v, mask);
                };
                run(es, l);
            }
            // GS: thread t of the batch at GSVS item t
            struct Out {
                std::vector<uint32_t> at; // dword offsets of the emitted vertices
                std::vector<size_t> cuts; // vertex counts at which strips end
                uint32_t lo = ~0u, hi = 0; // dwords written since the last emit
            };
            std::vector<Out> out(np);
            Stage gs = stage(kHwGs);
            if (gs.gprs < 2) fail("GS NUM_GPRS " + std::to_string(gs.gprs) + " without R1 of the vertex offsets");
            for (size_t f = 0; f < np; f += wave) {
                const uint32_t n = static_cast<uint32_t>(std::min<size_t>(wave, np - f));
                l.resize(n);
                for (uint32_t i = 0; i < n; ++i) {
                    static constexpr uint8_t kReg[6][2] = {{0, 0}, {0, 1}, {0, 3}, {1, 0}, {1, 1}, {1, 2}};
                    for (uint32_t k = 0; k < nv; ++k) l.reg(i, kReg[k][0])[kReg[k][1]] = static_cast<uint32_t>(((f + i) * nv + k) * es_item);
                    l.reg(i, 0)[2] = primid ? static_cast<uint32_t>(p0 + f + i) : 0xdead0000u;
                }
                gs.ring = [&](uint32_t dword, uint32_t lane, const uint32_t v[4], uint32_t mask) {
                    if (dword + 4 > gs_item) return fail("GS ring write at dword " + std::to_string(dword) + " beyond SQ_GSVS_RING_ITEMSIZE " + std::to_string(gs_item));
                    Out& o = out[f + lane];
                    o.lo = std::min(o.lo, dword), o.hi = std::max(o.hi, dword + 4);
                    ring_put(gs_base, (f + lane) * uint64_t{gs_item} + dword, v, mask);
                };
                gs.emit = [&](uint32_t lane, bool emit, bool cut) {
                    Out& o = out[f + lane];
                    if (emit) {
                        const uint32_t k = static_cast<uint32_t>(o.at.size());
                        if (k >= max_out) return fail("GS emits vertex " + std::to_string(k) + " beyond its " + std::to_string(max_out));
                        if (o.lo != k * vert_item || o.hi != (k + 1) * vert_item)
                            return fail("GS vertex " + std::to_string(k) + " written at dwords [" + std::to_string(o.lo) + ", " +
                                        std::to_string(o.hi) + "), not at its SQ_GS_VERT_ITEMSIZE slot");
                        o.at.push_back(static_cast<uint32_t>((f + lane) * uint64_t{gs_item} + k * vert_item));
                        o.lo = ~0u, o.hi = 0;
                    }
                    if (cut) o.cuts.push_back(o.at.size());
                };
                run(gs, l);
            }
            // the copy shader and the strips
            static constexpr uint32_t kPrim[3] = {1, 3, 6};
            for (const Out& o : out) {
                if (o.at.empty()) continue;
                std::vector<Vtx> v(o.at.size());
                run_vs(v, 0, o.at);
                for (const Vtx& x : v)
                    if ((x.pos_got & cl_.need) != cl_.need)
                        return fail("copy shader did not export every position vector that PA_CL_VS_OUT_CNTL enables");
                size_t s = 0;
                std::vector<size_t> cuts = o.cuts;
                cuts.push_back(v.size());
                for (size_t c : cuts) {
                    // the copy shader's strips to the stream buffers in the order of the GS threads (UNVERIFIED)
                    if (c > s && so) stream_out(kPrim[out_prim], v, s, c);
                    if (c > s && !kill) assemble(kPrim[out_prim], v, s, c);
                    s = std::max(s, c);
                }
            }
        }
    }

    // --- stream out (UNVERIFIED register semantics: linux r600d.h, Mesa r600_streamout.c) ---

    uint64_t zpass_[8] = {};      // the ZPass count of each render backend
    bool zpass_seen_ = false;
    const char* zpass_inexact_ = nullptr;
    uint32_t so_off_[4] = {};     // VGT_STRMOUT_BUFFER_OFFSET of each buffer in dwords: where its next vertex goes
    bool so_stale_ = false;       // drawn since the last SO_VGTSTREAMOUT_FLUSH: the CP's offset copies are old
    uint64_t so_needed_ = 0, so_written_ = 0; // PrimitiveStorageNeeded, NumPrimitivesWritten of stream 0

    // Vertices [first, end) as primitives to the enabled buffers while each whole primitive fits in all of them.
    // The grouper turns strips, fans and loops into lists with the provoking vertex in place (R6xx registers
    // VGT_GROUP_PRIM_TYPE PRIM_ORDER); UNVERIFIED which order: the software pipe's, the provoking vertex leading
    void stream_out(uint32_t prim, const std::vector<Vtx>& v, size_t first, size_t end) {
        using namespace mm;
        const size_t n = end - first;
        const bool lead = !(R(kPaSuScModeCntl) >> 19 & 1);
        const uint32_t en = R(kVgtStrmoutBufferEn);
        if (en >> 4) fail("VGT_STRMOUT_BUFFER_EN bits above the 4 buffers are not modelled");
        auto put = [&](std::initializer_list<size_t> ix) {
            ++so_needed_;
            const uint32_t nv = static_cast<uint32_t>(ix.size());
            bool fit = (en & 15) != 0;
            for (uint32_t b = 0; b < 4; ++b) {
                if (!(en >> b & 1)) continue;
                const uint32_t r = kVgtStrmoutBufferSize0 + b * 16, stride = R(r + 4);
                if (!stride) fail("VGT_STRMOUT_VTX_STRIDE_" + std::to_string(b) + " 0 of an enabled buffer");
                fit = fit && uint64_t{so_off_[b]} + uint64_t{nv} * stride <= R(r);
            }
            if (!fit) return;
            ++so_written_, ++count.so_prims;
            for (uint32_t b = 0; b < 4; ++b) {
                if (!(en >> b & 1)) continue;
                const uint32_t r = kVgtStrmoutBufferSize0 + b * 16, stride = R(r + 4);
                if (so_base_pending_ >> b & 1)
                    fail("VGT_STRMOUT_BUFFER_BASE_" + std::to_string(b) + " without STRMOUT_BASE_UPDATE (R7xx lock up, UNVERIFIED)");
                const uint64_t base = uint64_t{R(r + 8)} << 8;
                uint32_t k = 0;
                for (size_t i : ix) {
                    for (const auto& w : v[first + i].so) {
                        if (w[0] != b) continue;
                        if (w[1] >= stride) fail("MEM_STREAM dword " + std::to_string(w[1]) + " beyond VGT_STRMOUT_VTX_STRIDE_" + std::to_string(b));
                        const uint64_t a = base + (uint64_t{so_off_[b]} + uint64_t{k} * stride + w[1]) * 4;
                        uint8_t* p = at(a, 4);
                        if (!p) return fail("stream-out write at " + sqi::hex(a) + " outside VRAM");
                        abi::wr_le32(p, w[2]);
                        mark(a, 4, kSoDirty);
                    }
                    ++k;
                }
                so_off_[b] += nv * stride;
            }
        };
        switch (prim) {
        case 1: for (size_t i = 0; i < n; ++i) put({i}); break;
        case 2: for (size_t i = 0; i + 2 <= n; i += 2) put({i, i + 1}); break;
        case 3: for (size_t i = 0; i + 1 < n; ++i) put({i, i + 1}); break;
        case 4: for (size_t i = 0; i + 3 <= n; i += 3) put({i, i + 1, i + 2}); break;
        case 18:
            for (size_t i = 0; i + 1 < n; ++i) put({i, i + 1});
            if (n >= 2) put({n - 1, 0});
            break;
        case 5:
            for (size_t i = 1; i + 2 <= n; ++i) lead ? put({i, i + 1, 0}) : put({0, i, i + 1});
            break;
        case 6:
            for (size_t i = 0; i + 3 <= n; ++i) {
                if (!(i & 1)) put({i, i + 1, i + 2});
                else lead ? put({i, i + 2, i + 1}) : put({i + 1, i, i + 2});
            }
            break;
        default: fail("stream out of VGT primitive type " + std::to_string(prim) + " is not modelled"); break;
        }
    }

    // STRMOUT_BUFFER_UPDATE (UNVERIFIED: linux r600d.h:1607, Mesa r600_streamout.c:190): control STORE_BUFFER_FILLED_SIZE
    // 0, OFFSET_SOURCE 2:1 (0 packet, 2 memory, 3 none), SELECT_BUFFER 9:8; the filled size in bytes
    void so_buffer_update(const std::vector<uint32_t>& b) {
        const uint32_t ctl = b[0], buf = ctl >> 8 & 3, src = ctl >> 1 & 3;
        if (ctl & ~0x307u) fail("STRMOUT_BUFFER_UPDATE control bits " + sqi::hex(ctl & ~0x307u) + " are not modelled");
        if (ctl & 1) {
            if (so_stale_) fail("STRMOUT_BUFFER_UPDATE stores the filled size before SO_VGTSTREAMOUT_FLUSH updated the offsets");
            const uint64_t a = b[1] | uint64_t{b[2] & 0xff} << 32;
            uint8_t* p = (a & 3) ? nullptr : at(a, 4);
            if (!p) return fail("STRMOUT_BUFFER_UPDATE store address " + sqi::hex(a));
            abi::wr_le32(p, so_off_[buf] * 4);
        }
        if (src == 0) {
            so_off_[buf] = b[3];
        } else if (src == 2) {
            const uint64_t a = b[3] | uint64_t{b[4] & 0xff} << 32;
            const uint8_t* p = (a & 3) ? nullptr : at(a, 4);
            if (!p) return fail("STRMOUT_BUFFER_UPDATE load address " + sqi::hex(a));
            vgt_read(a, 4);
            so_off_[buf] = abi::rd_le32(p) / 4;
        } else if (src == 1) {
            fail("STRMOUT_BUFFER_UPDATE OFFSET_FROM_VGT_FILLED_SIZE is not modelled");
        }
    }

    // A draw that counts: quads that pass but write nothing are kept (DB_RENDER_OVERRIDE NOOP_CULL_DISABLE, R6xx
    // registers); R7xx counts exactly with PERFECT_ZPASS_COUNTS (UNVERIFIED: Mesa r600_state.c:1614, bit 15). The
    // next ZPASS_DONE after an earlier one reports the inexact count
    void zpass_check() {
        using namespace mm;
        if (!r700() && R(kDbRenderControl) >> 15 & 1) fail("DB_RENDER_CONTROL bit 15 is not an R6xx field");
        if (!(R(kDbRenderOverride) >> 9 & 1)) zpass_inexact_ = "without DB_RENDER_OVERRIDE NOOP_CULL_DISABLE: quads writing nothing may go uncounted";
        else if (r700() && !(R(kDbRenderControl) >> 15 & 1)) zpass_inexact_ = "on R7xx without DB_RENDER_CONTROL PERFECT_ZPASS_COUNTS";
    }

    // VGT_PRIMITIVE_TYPE PRIM_TYPE (R6xx registers)
    bool prim_modelled(uint32_t prim) {
        switch (prim) {
        case 1: case 2: case 3: case 4: case 5: case 6: case 18: case 19: case 20: case 21: return true;
        // UNVERIFIED: adjacency only in scenario G (the R6xx registers do not say what the VGT does with it otherwise)
        case 10: case 11: case 12:
            if ((R(mm::kVgtGsMode) & 3) == 3) return true;
            fail("VGT primitive type " + std::to_string(prim) + " (adjacency) without a geometry shader");
            break;
        case 13: fail("VGT primitive type 13 (triangle strip with adjacency) is not modelled"); break;
        case 7: case 8: case 9: case 14: case 15: fail("VGT primitive type " + std::to_string(prim) + " is reserved"); break;
        default: fail("VGT primitive type " + std::to_string(prim) + " is not modelled"); break;
        }
        return false;
    }

    // Primitives of the vertices [first, end) as GL assembles them. Provoking vertices (PROVOKING_VTX_LAST)
    // UNVERIFIED: GL 4.6 compatibility table 13.2; the R6xx registers (VGT_GROUP_PRIM_TYPE PRIM_ORDER) only say
    // that the VGT reorders strips, fans, loops and polygons for the correct provoking vertex
    // With pid_out_ set the primitives only number their provoking vertices
    std::vector<uint32_t>* pid_out_ = nullptr;
    uint32_t pid_next_ = 0;
    void assemble(uint32_t prim, const std::vector<Vtx>& v, size_t first, size_t end) {
        const size_t n = end - first;
        const bool last = R(mm::kPaSuScModeCntl) >> 19 & 1;
        auto V = [&](size_t i) { return &v[first + i]; };
        auto numbered = [&](size_t pv) { return pid_out_ && ((*pid_out_)[first + pv] = pid_next_++, true); };
        auto tri = [&](size_t a, size_t b, size_t c, size_t pv, uint8_t edges) {
            if (numbered(pv)) return;
            const Vtx* t[3] = {V(a), V(b), V(c)};
            triangle(t, V(pv), edges);
        };
        auto ln = [&](size_t a, size_t b, size_t pv) { numbered(pv) || (line(V(a), V(b), V(pv)), true); };
        // RETAIN_QUADS 0 "Decompose quads into triangles"; UNVERIFIED which diagonal
        auto quad = [&](size_t a, size_t b, size_t c, size_t d, size_t pv) {
            numbered(pv) || (tri(a, b, c, pv, 3), tri(a, c, d, pv, 6), true);
        };
        switch (prim) {
        case 1:
            for (size_t i = 0; i < n; ++i) numbered(i) || (point(V(i), V(i)), true);
            break;
        case 2:
            for (size_t i = 0; i + 2 <= n; i += 2) ln(i, i + 1, last ? i + 1 : i);
            break;
        case 3:
        case 18:
            for (size_t i = 0; i + 1 < n; ++i) ln(i, i + 1, last ? i + 1 : i);
            if (prim == 18 && n >= 2) ln(n - 1, 0, last ? 0 : n - 1);
            break;
        case 4:
            for (size_t i = 0; i + 3 <= n; i += 3) tri(i, i + 1, i + 2, last ? i + 2 : i, 7);
            break;
        case 5:
            for (size_t i = 1; i + 2 <= n; ++i) tri(0, i, i + 1, last ? i + 1 : i, 7);
            break;
        case 6: // odd triangles in the order i + 1, i, i + 2 keep the winding
            for (size_t i = 0; i + 3 <= n; ++i) tri(i & 1 ? i + 1 : i, i & 1 ? i : i + 1, i + 2, last ? i + 2 : i, 7);
            break;
        case 19:
            for (size_t i = 0; i + 4 <= n; i += 4) quad(i, i + 1, i + 2, i + 3, last ? i + 3 : i);
            break;
        case 20:
            for (size_t i = 0; i + 4 <= n; i += 2) quad(i, i + 1, i + 3, i + 2, last ? i + 3 : i);
            break;
        case 21: // a fan around vertex 0, which is the provoking vertex in both conventions
            if (pid_out_) { // one primitive (UNVERIFIED whether the VGT counts its triangles)
                if (n >= 3) numbered(0);
                break;
            }
            for (size_t i = 1; i + 2 <= n; ++i) tri(0, i, i + 1, 0, (i == 1 ? 1 : 0) | 2 | (i + 2 == n ? 4 : 0));
            break;
        }
    }

    int vs_param(uint32_t sem) {
        const uint32_t exports = (R(mm::kSpiVsOutConfig) >> 1 & 31) + 1;
        int param = -1;
        for (uint32_t k = 0; k < exports; ++k)
            if ((R(mm::kSpiVsOutId0 + k / 4 * 4) >> (k % 4 * 8) & 0xff) == sem) param = static_cast<int>(k);
        return param;
    }

    // PA_CL_CLIP_CNTL: UCP_ENA_0-5 0-5, PS_UCP_MODE 15:14, CLIP_DISABLE 16, UCP_CULL_ONLY_ENA 17,
    // DX_CLIP_SPACE_DEF 19, DX_LINEAR_ATTR_CLIP_ENA 24, ZCLIP_NEAR_DISABLE 26, ZCLIP_FAR_DISABLE 27.
    // PA_CL_VS_OUT_CNTL: CLIP_DIST_ENA_0-7 7:0, CULL_DIST_ENA_0-7 15:8, USE_VTX_POINT_SIZE 16, USE_VTX_EDGE_FLAG 17,
    // USE_VTX_RENDER_TARGET_INDX 18, USE_VTX_VIEWPORT_INDX 19, USE_VTX_KILL_FLAG 20, VS_OUT_MISC_VEC_ENA 21,
    // VS_OUT_CCDIST0_VEC_ENA 22, VS_OUT_CCDIST1_VEC_ENA 23
    void pa_setup() {
        using namespace mm;
        const uint32_t clip = R(kPaClClipCntl), out = R(kPaClVsOutCntl);
        cl_ = ClipState{};
        if (out & 0x180000u) fail("PA_CL_VS_OUT_CNTL USE_VTX_VIEWPORT_INDX and _KILL_FLAG are not modelled");
        if (out >> 17 & 1 && !(out >> 21 & 1)) fail("PA_CL_VS_OUT_CNTL USE_VTX_EDGE_FLAG without VS_OUT_MISC_VEC_ENA");
        if (out >> 16 & 1 && !(out >> 21 & 1)) fail("PA_CL_VS_OUT_CNTL USE_VTX_POINT_SIZE without VS_OUT_MISC_VEC_ENA");
        for (uint32_t i = 0; i < 8; ++i)
            if (out >> i & 0x101 && !(out >> (22 + i / 4) & 1))
                fail("PA_CL_VS_OUT_CNTL CLIP_DIST_ENA_" + std::to_string(i) + " or CULL_DIST_ENA_" + std::to_string(i) +
                     " without VS_OUT_CCDIST" + std::to_string(i / 4) + "_VEC_ENA");
        // UNVERIFIED: POS exports 61-63 fill the enabled vectors in the order misc, ccdist0, ccdist1
        // (mesa sfn_shader_vs.cpp:235)
        uint32_t k = 1;
        for (uint32_t vec = 0; vec < 3; ++vec)
            if (out >> (21 + vec) & 1) cl_.slot[k++] = static_cast<uint8_t>(vec + 1), cl_.need |= static_cast<uint8_t>(2u << vec);
        const bool all = R(kPaSuScModeCntl) >> 20 & 1; // PERSP_CORR_DIS
        const uint32_t ninterp = std::min<uint32_t>(R(kSpiPsInControl0) & 0x3f, 32);
        for (uint32_t i = 0; i < ninterp; ++i) {
            const uint32_t c = R(kSpiPsInputCntl0 + 4 * i);
            const int param = vs_param(c & 0xff);
            if (param >= 0 && (all || c >> 12 & 1)) cl_.linear_params |= 1u << param;
        }
        cl_.off = clip >> 16 & 1;
        if (cl_.off) {
            if (clip & 0x3f || out & 0xffff)
                fail("UCP_ENA, CLIP_DIST_ENA or CULL_DIST_ENA with PA_CL_CLIP_CNTL CLIP_DISABLE: the documents leave open whether they apply");
            return;
        }
        cl_.dx = clip >> 19 & 1, cl_.linear = clip >> 24 & 1, cl_.ucp_mode = clip >> 14 & 3;
        // Guard band: x and y clip at +-CLIP_ADJ * W, primitives wholly beyond +-DISC_ADJ * W are dropped; 1.0 is
        // no guard band. Beyond the viewport only the scissors limit what is drawn. UNVERIFIED reading of the names.
        const uint32_t gb[4] = {R(kPaClGbHorzClipAdj), R(kPaClGbVertClipAdj), R(kPaClGbHorzDiscAdj), R(kPaClGbVertDiscAdj)};
        for (uint32_t i = 0; i < 4; ++i) {
            const float f = sqi::uf(gb[i]);
            if (!(f > 0) || std::isinf(f)) fail("PA_CL_GB_*_ADJ " + sqi::hex(gb[i]) + " is not a positive float");
            (i < 2 ? cl_.clip : cl_.disc)[i & 1] = f;
        }
        for (uint8_t p = 0; p < 4; ++p) cl_.clip_planes.push_back(p);
        for (uint8_t p = 4; p < 6; ++p)
            if (!(clip >> (22 + p) & 1)) cl_.clip_planes.push_back(p), cl_.point_planes.push_back(p);
        for (uint8_t d = 0; d < 4; ++d) cl_.cull_planes.push_back(kPlaneDisc + d), cl_.point_planes.push_back(kPlaneDisc + d);
        // UCP_CULL_ONLY_ENA: cull against the user planes, no clipping; UNVERIFIED: planes in clip space
        for (uint8_t i = 0; i < 6; ++i)
            if (clip >> i & 1) {
                for (uint32_t c = 0; c < 4; ++c) cl_.ucp[i][c] = sqi::uf(R(kPaClUcp0X + 16 * i + 4 * c));
                (clip >> 17 & 1 ? cl_.cull_planes : cl_.clip_planes).push_back(6 + i);
                cl_.point_planes.push_back(6 + i);
            }
        // CULL_DIST: "If all verts of a primitive are outside (culldist<0), then primitive is discarded"
        for (uint8_t i = 0; i < 8; ++i) {
            if (out >> i & 1) cl_.clip_planes.push_back(12 + i), cl_.point_planes.push_back(12 + i);
            if (out >> (8 + i) & 1) cl_.cull_planes.push_back(12 + i), cl_.point_planes.push_back(12 + i);
        }
        // UNVERIFIED: W > 0, which the x/y planes imply except at x = y = W = 0
        cl_.clip_planes.push_back(kPlaneW), cl_.point_planes.push_back(kPlaneW);
    }

    // POS export 60 + k after the position
    void pos_export(Vtx& x, uint32_t k, const uint32_t c[4], uint32_t mask) {
        const uint8_t kind = cl_.slot[k];
        if (kind == 0xff)
            return fail("VS exports position " + std::to_string(60 + k) +
                        " beyond the vectors PA_CL_VS_OUT_CNTL VS_OUT_*_VEC_ENA enables");
        float* d = kind == 1 ? x.misc : x.cc + (kind - 2) * 4;
        for (int i = 0; i < 4; ++i)
            if (mask >> i & 1) d[i] = sqi::uf(c[i]);
        x.pos_got |= static_cast<uint8_t>(1u << kind);
    }

    // Signed distance to plane p; inside >= 0. Frustum: x, y within +-W, z within -W..W (GL) or 0..W
    // (DX_CLIP_SPACE_DEF) as PA_CL_CLIP_CNTL defines the clip space
    double plane(const Vtx& v, uint32_t p) const {
        const double x = v.pos[0], y = v.pos[1], z = v.pos[2], w = v.pos[3];
        if (p < 4) return cl_.clip[p >> 1] * w + ((p & 1) ? 1 : -1) * ((p >> 1) ? y : x);
        if (p == 4) return cl_.dx ? z : z + w;
        if (p == 5) return w - z;
        if (p < 12) {
            const float* u = cl_.ucp[p - 6];
            return u[0] * x + u[1] * y + u[2] * z + u[3] * w;
        }
        if (p < 20) return v.cc[p - 12];
        if (p == kPlaneW) return w - std::numeric_limits<float>::min();
        const uint32_t d = p - kPlaneDisc;
        return cl_.disc[d >> 1] * w + ((d & 1) ? 1 : -1) * ((d >> 1) ? y : x);
    }

    // A vertex at t from a to b in clip space: perspective correct for the interpolation that follows. With
    // DX_LINEAR_ATTR_CLIP_ENA linear parameters use the screen-space position (UNVERIFIED reading of the name).
    Vtx lerp_vtx(const Vtx& a, const Vtx& b, double t) const {
        auto mix = [](double x, double y, double u) { return x + u * (y - x); };
        Vtx r;
        for (int k = 0; k < 4; ++k) r.pos[k] = static_cast<float>(mix(a.pos[k], b.pos[k], t));
        const double den = (1 - t) * a.pos[3] + t * b.pos[3];
        const double ts = cl_.linear && den != 0 ? t * b.pos[3] / den : t;
        r.params = a.params & b.params;
        for (uint32_t k = 0; k < 32; ++k) {
            if (!(r.params >> k & 1)) continue;
            const double u = cl_.linear_params >> k & 1 ? ts : t;
            for (int c = 0; c < 4; ++c)
                r.param[k][c] = sqi::fu(static_cast<float>(mix(sqi::uf(a.param[k][c]), sqi::uf(b.param[k][c]), u)));
        }
        for (int c = 0; c < 4; ++c) r.misc[c] = static_cast<float>(mix(a.misc[c], b.misc[c], t));
        for (int c = 0; c < 8; ++c) r.cc[c] = static_cast<float>(mix(a.cc[c], b.cc[c], t));
        r.has_pos = a.has_pos && b.has_pos, r.pos_got = a.pos_got & b.pos_got;
        return r;
    }

    // Sutherland-Hodgman against the clip planes; new vertices from the inside vertex so that shared edges match
    bool clip_polygon(std::vector<const Vtx*>& poly, std::list<Vtx>& pool) {
        for (uint8_t p : cl_.cull_planes)
            if (std::all_of(poly.begin(), poly.end(), [&](const Vtx* v) { return plane(*v, p) < 0; })) return false;
        std::vector<const Vtx*> out;
        for (uint8_t p : cl_.clip_planes) {
            out.clear();
            for (size_t i = 0; i < poly.size(); ++i) {
                const Vtx *a = poly[i], *b = poly[(i + 1) % poly.size()];
                const double da = plane(*a, p), db = plane(*b, p);
                if (da >= 0) out.push_back(a);
                if ((da >= 0) == (db >= 0)) continue;
                pool.push_back(da >= 0 ? lerp_vtx(*a, *b, da / (da - db)) : lerp_vtx(*b, *a, db / (db - da)));
                out.push_back(&pool.back());
            }
            poly.swap(out);
            if (poly.size() < 3) return false;
        }
        return true;
    }

    // max(|dz/dx|, |dz/dy|) of the window z plane, per pixel
    static double z_slope(const SVtx* s) {
        const double x1 = (s[1].x - s[0].x) / 256.0, y1 = (s[1].y - s[0].y) / 256.0;
        const double x2 = (s[2].x - s[0].x) / 256.0, y2 = (s[2].y - s[0].y) / 256.0;
        const double z1 = s[1].z - s[0].z, z2 = s[2].z - s[0].z, det = x1 * y2 - x2 * y1;
        if (det == 0) return 0;
        return std::max(std::fabs((z1 * y2 - z2 * y1) / det), std::fabs((x1 * z2 - x2 * z1) / det));
    }

    // PA_SU_POLY_OFFSET_*: SCALE * slope + OFFSET * r, clamped by CLAMP ("maximum (if clamp is positive) or minimum
    // (if clamp is negative)"). DB_FMT_CNTL: POLY_OFFSET_NEG_NUM_DB_BITS 7:0 (signed), POLY_OFFSET_DB_IS_FLOAT_FMT 8.
    // UNVERIFIED equation, the registers name only the fields: GL r = 2^NEG_NUM_DB_BITS (fixed) or
    // 2^(exponent of max |z| + NEG_NUM_DB_BITS) (float); SCALE per 1/16 pixel (mesa r600_state.c:522 writes
    // offset_scale * 16); a CLAMP of 0 does not clamp (GL)
    double poly_offset(double slope, double zmax, bool back) {
        using namespace mm;
        const uint32_t at = kPaSuPolyOffsetFrontScale + (back ? 8 : 0), fmt = R(kPaSuPolyOffsetDbFmtCntl);
        const int32_t bits = sext(fmt & 0xff, 8);
        if (db_.ok) {
            // "for fixed point formats ... -16, -24, for float formats ... mantissa bits (i.e. -23)"
            const bool flt = db_.format == 6 || db_.format == 7;
            const int32_t want = flt ? -23 : db_.format == 1 ? -16 : -24;
            if (bits != want || static_cast<bool>(fmt >> 8 & 1) != flt)
                fail("PA_SU_POLY_OFFSET_DB_FMT_CNTL does not match DB_DEPTH_INFO FORMAT " + std::to_string(db_.format));
        }
        int e = 0;
        if (fmt >> 8 & 1) {
            if (zmax > 0) std::frexp(zmax, &e), e -= 1;
            else e = -126;
        }
        double o = sqi::uf(R(at)) / 16.0 * slope + sqi::uf(R(at + 4)) * std::ldexp(1.0, e + bits);
        const float clamp = sqi::uf(R(kPaSuPolyOffsetClamp));
        if (clamp > 0) o = std::min<double>(o, clamp);
        else if (clamp < 0) o = std::max<double>(o, clamp);
        return o;
    }

    // Two triangles (0, 1, 2), (0, 2, 3) of a point square or line parallelogram, in the fill rule of triangles
    int64_t line_dir_[2] = {0, 0}; // major direction of the line being drawn
    struct Stipple {
        bool on = false;
        int64_t first = 0, step = 1; // major axis pixel of count stip_count_, direction
        uint32_t pattern = 0, factor = 1;
    } stip_;
    uint64_t stip_count_ = 0; // PA_SC_LINE_STIPPLE's pixel counter
    bool edge_lines_ = false; // the lines are a triangle's edges: the counter goes on across them

    void quad_raster(const SVtx* q, bool front, const Vtx* provoking) {
        static const int kTri[2][3] = {{0, 1, 2}, {0, 2, 3}};
        for (const auto& t : kTri) {
            SVtx s[3] = {q[t[0]], q[t[1]], q[t[2]]};
            int64_t a = cross(s[0], s[1], s[2]);
            if (!a) continue;
            if (a < 0) std::swap(s[1], s[2]), a = -a;
            raster(s, a, front, provoking);
        }
    }

    // A line: clipped in clip space, then PA_SU_LINE_CNTL WIDTH 15:0 "1/2 width of line, in subpixels; (16.0)
    // fixed" (UNVERIFIED: a subpixel is 1/16 pixel, mesa r600_state.c:569 writes 12.4). PA_SC_LINE_CNTL
    // EXPAND_LINE_WIDTH 9 "expanded by the 1/cos(a)": a rectangle of the width; without it the width along the minor
    // axis. UNVERIFIED: no extension at the ends; the quad's corners carry the parameters of their end vertex, so
    // parameters follow the major axis (parallelogram, as Vulkan non-strict lines) instead of GL's projection; the
    // pipe test's reference draws them so too (pipe::Raster::line_major), case_line_params is the hardware check.
    void line(const Vtx* a, const Vtx* b, const Vtx* provoking, bool front = true, const double* dz = nullptr) {
        using namespace mm;
        ++count.lines;
        const Vtx* const ends[2] = {a, b};
        prim_rtai(ends, 2, provoking);
        const uint32_t lc = R(kPaScLineCntl);
        const bool stip = R(kPaScModeCntl) >> 2 & 1;
        const uint32_t ls = R(kPaScLineStipple);
        if (stip && ls >> 28 & 1) fail("PA_SC_LINE_STIPPLE PATTERN_BIT_ORDER big is not modelled");
        if (stip && !(ls >> 29 & 3)) fail("PA_SC_LINE_STIPPLE AUTO_RESET_CNTL 0 (never) is not modelled");
        if (stip && (ls >> 29 & 3) == 1 && !edge_lines_) stip_count_ = 0; // at each primitive
        if (lc >> 8 & 1 || lc >> 10 & 1) fail("PA_SC_LINE_CNTL USE_BRES_CNTL and LAST_PIXEL are not modelled");
        if (ms_.on) fail("multisampled lines are not modelled");
        if ((R(kClipRectRule) & 0xffff) != 0xffff) fail("PA_SC_CLIPRECT_RULE: clip rectangles are not modelled");
        Vtx ca, cb;
        if (!cl_.off) {
            for (uint8_t p : cl_.cull_planes)
                if (plane(*a, p) < 0 && plane(*b, p) < 0) return;
            double t0 = 0, t1 = 1;
            for (uint8_t p : cl_.clip_planes) {
                const double da = plane(*a, p), db = plane(*b, p);
                if (da < 0 && db < 0) return;
                if (da < 0) t0 = std::max(t0, da / (da - db));
                else if (db < 0) t1 = std::min(t1, da / (da - db));
            }
            if (t0 >= t1) return;
            if (t0 > 0) ca = lerp_vtx(*a, *b, t0);
            if (t1 < 1) cb = lerp_vtx(*a, *b, t1);
            if (t0 > 0) a = &ca;
            if (t1 < 1) b = &cb;
        }
        double x0, y0, z0, rw0, x1, y1, z1, rw1;
        window_f(*a, x0, y0, z0, rw0), window_f(*b, x1, y1, z1, rw1);
        if (!window_ok(x0, y0, z0, rw0) || !window_ok(x1, y1, z1, rw1)) return;
        const uint32_t vtx = R(kPaSuVtxCntl);
        const int64_t X0 = quantize(x0, vtx), Y0 = quantize(y0, vtx), X1 = quantize(x1, vtx), Y1 = quantize(y1, vtx);
        const int64_t dx = X1 - X0, dy = Y1 - Y0, h = int64_t{R(kPaSuLineCntl) & 0xffff} * 16;
        if ((!dx && !dy) || !h) return;
        int64_t ox = 0, oy = 0;
        if (lc >> 9 & 1) {
            const double len = std::hypot(static_cast<double>(dx), static_cast<double>(dy));
            ox = std::llround(static_cast<double>(-dy * h) / len), oy = std::llround(static_cast<double>(dx * h) / len);
        } else if (std::llabs(dx) >= std::llabs(dy)) {
            oy = h;
        } else {
            ox = h;
        }
        // POLY_OFFSET_PARA_ENABLE 13 "for non-triangle primitives", FRONT registers (UNVERIFIED), no slope
        double off = dz ? *dz : 0;
        if (!dz && R(kPaSuScModeCntl) >> 13 & 1) off = poly_offset(0, std::max(std::fabs(z0), std::fabs(z1)), false);
        const int64_t cx[4] = {X0 - ox, X0 + ox, X1 + ox, X1 - ox}, cy[4] = {Y0 - oy, Y0 + oy, Y1 + oy, Y1 - oy};
        SVtx q[4];
        for (int k = 0; k < 4; ++k) {
            const bool end = k >= 2;
            q[k] = {cx[k], cy[k], (end ? z1 : z0) + off, end ? rw1 : rw0, end ? b : a};
        }
        prim_ = PrimCtx{PrimCtx::kLine};
        const bool xmajor = std::llabs(dx) >= std::llabs(dy);
        line_dir_[0] = xmajor ? (dx > 0 ? 1 : -1) : 0, line_dir_[1] = xmajor ? 0 : (dy > 0 ? 1 : -1);
        // stipple: major axis pixel centres from the start in to the end out, as the diamond exit rule lights them
        // (UNVERIFIED: the counter of a clipped line starts at its clipped end)
        int64_t span = 0;
        if (stip) {
            const int64_t a0 = (xmajor ? X0 : Y0) - 128, a1 = (xmajor ? X1 : Y1) - 128;
            const bool up = a1 > a0;
            const int64_t f = up ? (a0 + 255) >> 8 : a0 >> 8, e = up ? (a1 + 255) >> 8 : a1 >> 8;
            stip_ = {true, f, up ? 1 : -1, ls & 0xffff, (ls >> 16 & 0xff) + 1};
            span = up ? e - f : f - e;
        }
        quad_raster(q, front, provoking);
        line_dir_[0] = line_dir_[1] = 0;
        stip_.on = false, stip_count_ += static_cast<uint64_t>(span);
    }

    // A point: dropped when its vertex is outside a plane (no clipping). Square of PA_SU_POINT_SIZE HEIGHT 15:0,
    // WIDTH 31:16 (half sizes, 12.4 pixels) or with USE_VTX_POINT_SIZE the VS_OUT_MISC_VEC x clamped to
    // PA_SU_POINT_MINMAX MIN_SIZE 15:0, MAX_SIZE 31:16 (radii, 12.4). UNVERIFIED: the vertex size is the diameter
    // (mesa r600_state.c:566 programs MINMAX as size / 2); round to nearest 1/16; fill rule of triangles.
    void point(const Vtx* v, const Vtx* provoking, bool front = true, const double* dz = nullptr) {
        prim_rtai(&v, 1, provoking);
        using namespace mm;
        ++count.points;
        if (ms_.on) fail("multisampled points are not modelled");
        if ((R(kClipRectRule) & 0xffff) != 0xffff) fail("PA_SC_CLIPRECT_RULE: clip rectangles are not modelled");
        if (!cl_.off)
            for (uint8_t p : cl_.point_planes) {
                // PS_UCP_MODE 0 "Cull using distance from center of point"
                if (p >= 6 && p < 20 && cl_.ucp_mode)
                    return fail("PA_CL_CLIP_CNTL PS_UCP_MODE " + std::to_string(cl_.ucp_mode) + " is not modelled");
                if (plane(*v, p) < 0) return;
            }
        const uint32_t size = R(kPaSuPointSize);
        int64_t rx = size >> 16, ry = size & 0xffff;
        if (R(kPaClVsOutCntl) >> 16 & 1) {
            const uint32_t minmax = R(kPaSuPointMinmax);
            double r = v->misc[0] * 8.0; // diameter / 2 in 1/16 pixel
            if (!(r > (minmax & 0xffff))) r = minmax & 0xffff;
            if (r > (minmax >> 16)) r = minmax >> 16;
            rx = ry = std::llround(r);
        }
        if (!rx || !ry) return;
        SVtx c;
        if (!window(v, c)) return;
        if (dz) c.z += *dz;
        else if (R(kPaSuScModeCntl) >> 13 & 1) c.z += poly_offset(0, std::fabs(c.z), false);
        rx *= 16, ry *= 16;
        prim_ = PrimCtx{PrimCtx::kPoint, c.x, c.y, rx, ry};
        SVtx q[4] = {c, c, c, c};
        q[0].x -= rx, q[0].y -= ry, q[1].x += rx, q[1].y -= ry, q[2].x += rx, q[2].y += ry, q[3].x -= rx, q[3].y += ry;
        quad_raster(q, front, provoking);
    }

    // SPI_INTERP_CONTROL_0 PNT_SPRITE_ENA 1 and SPI_PS_INPUT_CNTL PT_SPRITE_TEX 17: inputs replaced on points
    std::vector<uint32_t> sprite_inputs(uint32_t ninterp) {
        using namespace mm;
        std::vector<uint32_t> r;
        const uint32_t ic = R(kSpiInterpControl0);
        if (prim_.kind != PrimCtx::kPoint || !(ic >> 1 & 1)) return r;
        for (uint32_t c = 0; c < 4; ++c)
            if ((ic >> (2 + 3 * c) & 7) > 4) fail("SPI_INTERP_CONTROL_0 PNT_SPRITE_OVRD_" + std::string(1, "XYZW"[c]) + " is reserved");
        for (uint32_t i = 0; i < std::min<uint32_t>(ninterp, 32); ++i)
            if (R(kSpiPsInputCntl0 + 4 * i) >> 17 & 1) r.push_back(i);
        return r;
    }

    // PNT_SPRITE_OVRD_X/Y/Z/W 4:2, 7:5, 10:8, 13:11: 0 0.0, 1 1.0, 2 S, 3 T, 4 keep; S 0 at the left;
    // PNT_SPRITE_TOP_1 14: "T is 1.0 at top of primitive", else at the bottom (window y grows downwards)
    void sprite_coords(uint32_t* g, int64_t px, int64_t py) {
        const uint32_t ic = R(mm::kSpiInterpControl0);
        const double s = static_cast<double>(px - (prim_.x - prim_.rx)) / static_cast<double>(2 * prim_.rx);
        double t = static_cast<double>(py - (prim_.y - prim_.ry)) / static_cast<double>(2 * prim_.ry);
        if (ic >> 14 & 1) t = 1 - t;
        for (uint32_t c = 0; c < 4; ++c) {
            const uint32_t sel = ic >> (2 + 3 * c) & 7;
            if (sel < 4) g[c] = sel == 0 ? 0u : sel == 1 ? sqi::kOne : sqi::fu(static_cast<float>(sel == 2 ? s : t));
        }
    }
};

} // namespace emu::r600
