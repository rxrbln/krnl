// PowerVR Rogue BXE-4-32 persistent TA/3D programmable raster runtime
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-rogue/raster.h"
#include "abi/endian.h"
#include "common/klog.h"
#include "common/ring_client.h"
#include "drivers/pvr-rogue/boot.h"
#include "drivers/pvr-rogue/cs_data.h"
#include "drivers/pvr-rogue/fw_defs.h"
#include "drivers/pvr-rogue/mmu.h"
#include "drivers/pvr-rogue/pds.h"
#include "drivers/pvr-rogue/rt.h"
#include "drivers/pvr-rogue/target.h"
#include "drivers/pvr-rogue/tri_capture.h"
#include "drivers/pvr-rogue/usc.h"

namespace pvr::rogue::raster {

namespace {

constexpr uint64_t kGeneralVa = 0x0000000200000000ULL;
constexpr uint32_t kPcIndex = 8u; // (kGeneralVa >> 30) & 0x3ff
static_assert(((kGeneralVa >> 30) & 0x3ffu) == kPcIndex);

constexpr uint64_t kPdsCapVa = fw::kPdsExecHeapBase + 0x0000004000ULL;
constexpr uint64_t kUscCapVa = fw::kUscExecHeapBase + 0x0000018000ULL;
constexpr uint64_t kPdsCsVa = fw::kPdsExecHeapBase + 0x0000008000ULL;
constexpr uint64_t kUscCsVa = fw::kUscExecHeapBase + 0x0000020000ULL;
constexpr uint64_t kGenVdmStateVa = kGeneralVa + 0x34000ULL;
constexpr uint64_t kGenTaStateVa = kGeneralVa + 0x35000ULL;

constexpr uint32_t kGenIdxOff = 0x03000u;
constexpr uint32_t kGenVtxOff = 0x06000u;
constexpr uint32_t kGenVdmOff = 0x07000u;
constexpr uint32_t kGenPppOff = 0x17000u;
constexpr uint64_t kGenVheapVa = kGeneralVa + 0x23000ULL;
constexpr uint64_t kGenMlistVa = kGeneralVa + 0x24000ULL;
constexpr uint64_t kGenCallStackVa = kGeneralVa + 0x30000ULL;

// Geometry arenas mapped in the General heap PT just above the 64-page fixture
// window (page 0x40 vertices, page 0x80 indices).
constexpr uint32_t kGenPages = 64u;
constexpr uint32_t kGenVbPage = 0x40u;
constexpr uint32_t kGenVbPages = 64u; // 256 KiB = 8192 vertices * 32 bytes
constexpr uint32_t kGenIbPage = 0x80u;
constexpr uint32_t kGenIbPages = 8u; // 32 KiB = 16384 uint16 indices
constexpr uint32_t kGenRgnPage = 0x100u;
constexpr uint32_t kGenRgnPages = 32u; // 128 KiB region headers
constexpr uint32_t kGenTpcPage = 0x140u;
constexpr uint32_t kGenTpcPages = 64u; // 256 KiB tail pointer / TPC array
constexpr uint64_t kGenVbVa = kGeneralVa + uint64_t{kGenVbPage} * mmu::kPageSize;
constexpr uint64_t kGenIbVa = kGeneralVa + uint64_t{kGenIbPage} * mmu::kPageSize;
constexpr uint64_t kGenRgnVa = kGeneralVa + uint64_t{kGenRgnPage} * mmu::kPageSize;
constexpr uint64_t kGenTpcVa = kGeneralVa + uint64_t{kGenTpcPage} * mmu::kPageSize;
static_assert(static_cast<uint32_t>(kMaxVertices) * 32u <= kGenVbPages * mmu::kPageSize);
static_assert(static_cast<uint32_t>(kMaxVertices) * 2u <= kGenIbPages * mmu::kPageSize);

// Unused auxiliary heap tail layout (0x15000..0x1b800, before the UFO words).
constexpr uint32_t kRenderCtxOff = 0x15000u;
constexpr uint32_t kHwrtOff = 0x15400u;
constexpr uint32_t kHwrtCommonOff = 0x15500u;
constexpr uint32_t kFreelistOff = 0x15600u;
constexpr uint32_t kTaCtlOff = 0x15700u;
constexpr uint32_t k3dCtlOff = 0x15780u;
constexpr uint32_t kTaCcbOff = 0x15800u;
constexpr uint32_t k3dCcbOff = 0x17800u;
constexpr uint32_t kTaStateOff = 0x19800u;
constexpr uint32_t k3dStateOff = 0x1A800u;
constexpr uint32_t kTaUfoOff = 0x1F010u;
constexpr uint32_t k3dUfoOff = 0x1F014u;

constexpr uint32_t kTaUfoVal = 0x55aa2001u;
constexpr uint32_t k3dUfoVal = 0x55aa2002u;
constexpr uint32_t kUfoSentinel = 0xDEADBEEFu;
constexpr uint32_t kLocalFreelistPages = 1024u;
constexpr uint32_t kGlobalFreelistPages = 1024u;
constexpr uint32_t kFreelistChunks = 16u; // 1024 pages / 64-page kDmaAlloc maximum
constexpr uint32_t kFreelistTableOff = 0x20000u;
constexpr uint64_t kFreelistTableVa = kGeneralVa + kFreelistTableOff;

struct Dma {
    uint8_t* cpu = nullptr;
    uint64_t pa = 0;
    uint32_t pages = 0;
    uint32_t bytes() const { return pages * mmu::kPageSize; }
};

struct Runtime {
    bool ready = false;
    bool hw_lost = false;
    abi::IoRing* ring = nullptr;
    const RogueDevice* dev = nullptr;
    Dma gen{}, pds{}, usc{}, pdcs{}, usccs{}, halt{}, usc_static{}, pd{}, pt{};
    Dma vb{}, ib{}, rgn{}, tpc{};
    Dma fl_chunks[3][kFreelistChunks]{};
    uint8_t fl_nchunks[3]{};
    uint32_t fl_count[3]{};
    uint32_t draws = 0;
    uint32_t failures = 0;
};

Runtime g_r{};

uint32_t rd32(const uint8_t* p, uint32_t off) {
    uint32_t v = 0;
    __builtin_memcpy(&v, p + off, sizeof(v));
    return abi::le32_to_cpu(v);
}
void wr32(uint8_t* p, uint32_t off, uint32_t v) {
    v = abi::cpu_to_le32(v);
    __builtin_memcpy(p + off, &v, sizeof(v));
}
void wr16(uint8_t* p, uint32_t off, uint16_t v) {
    v = abi::cpu_to_le16(v);
    __builtin_memcpy(p + off, &v, sizeof(v));
}
void wr64(uint8_t* p, uint32_t off, uint64_t v) {
    v = abi::cpu_to_le64(v);
    __builtin_memcpy(p + off, &v, sizeof(v));
}
uint32_t f32bits(float v) {
    uint32_t u = 0;
    __builtin_memcpy(&u, &v, sizeof(u));
    return u;
}
uint32_t aux_fw(uint32_t off) { return fw::kMipsHeapBase + fw::kAuxHeapOffset + off; }

bool flush_range(const void* va, size_t bytes) {
    return va && bytes && rt::flush_cpu(va, bytes);
}

bool alloc_dma(abi::IoRing& ring, uint32_t pages, uint32_t tag, Dma& out) {
    uint64_t pa = 0, va = 0;
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0,
                               pages * mmu::kPageSize, 0, tag);
    q.aux[0] = reinterpret_cast<uintptr_t>(&pa);
    q.aux[1] = reinterpret_cast<uintptr_t>(&va);
    q.aux[2] = 0;
    if (usr::ring_call(ring, q) != 0 || pa == 0 || va == 0) return false;
    out.cpu = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
    out.pa = pa;
    out.pages = pages;
    __builtin_memset(out.cpu, 0, out.bytes());
    return ((pa & (mmu::kPageSize - 1u)) == 0) && ((pa >> 40) == 0);
}

bool alloc_freelist(abi::IoRing& ring, uint32_t pages, uint32_t tag,
                    Dma* chunks, uint8_t& nchunks) {
    nchunks = 0;
    uint32_t left = pages;
    while (left) {
        uint32_t batch = left > 64u ? 64u : left;
        if (nchunks >= kFreelistChunks || !alloc_dma(ring, batch, tag + nchunks, chunks[nchunks]))
            return false;
        left -= batch;
        ++nchunks;
    }
    return true;
}

void copy_blob(uint8_t* dst, uint32_t dst_off, uint32_t dst_bytes,
               const uint8_t* src, uint32_t src_bytes) {
    __builtin_memset(dst + dst_off, 0, dst_bytes);
    __builtin_memcpy(dst + dst_off, src, src_bytes < dst_bytes ? src_bytes : dst_bytes);
}

bool map_region(const RogueDevice& d, const Dma& gen, const Dma& vb, const Dma& ib,
                const Dma& rgn, const Dma& tpc, const Dma& pds, const Dma& usc,
                const Dma& pdcs, const Dma& usccs, const Dma& halt, const Dma& usc_static,
                Dma& pd, Dma& pt) {
    if (!d.mmu_pc || !d.mmu_pds_pt || !d.mmu_usc_pt) return false;
    if (rd32(d.mmu_pc, kPcIndex * 4u) != 0u) return false;
    if (rd32(d.mmu_pc, 0x100u * 4u) == 0u) return false; // runtime arena PC entry
    wr32(d.mmu_pc, kPcIndex * 4u, mmu::pc_entry(pd.pa));
    if (!flush_range(d.mmu_pc, mmu::kPcBytes)) return false;

    wr64(pd.cpu, 0, mmu::pd_entry(pt.pa));
    if (!flush_range(pd.cpu, mmu::kPdBytes)) return false;
    for (uint32_t i = 0; i < gen.pages; ++i) {
        // General pages 0x18/0x19 alias the captured USC pages for the vendor
        // texture-state descriptor alias at General VA 0x200018540.
        uint64_t pa = gen.pa + uint64_t{i} * mmu::kPageSize;
        if (i == 0x18u) pa = usc.pa;
        else if (i == 0x19u) pa = usc.pa + mmu::kPageSize;
        wr64(pt.cpu, i * 8u, mmu::pte_entry(pa, mmu::kPteSlcBypass));
    }
    for (uint32_t i = 0; i < vb.pages; ++i)
        wr64(pt.cpu, (kGenVbPage + i) * 8u,
             mmu::pte_entry(vb.pa + uint64_t{i} * mmu::kPageSize, mmu::kPteSlcBypass));
    for (uint32_t i = 0; i < ib.pages; ++i)
        wr64(pt.cpu, (kGenIbPage + i) * 8u,
             mmu::pte_entry(ib.pa + uint64_t{i} * mmu::kPageSize, mmu::kPteSlcBypass));
    for (uint32_t i = 0; i < rgn.pages; ++i)
        wr64(pt.cpu, (kGenRgnPage + i) * 8u,
             mmu::pte_entry(rgn.pa + uint64_t{i} * mmu::kPageSize, mmu::kPteSlcBypass));
    for (uint32_t i = 0; i < tpc.pages; ++i)
        wr64(pt.cpu, (kGenTpcPage + i) * 8u,
             mmu::pte_entry(tpc.pa + uint64_t{i} * mmu::kPageSize, mmu::kPteSlcBypass));
    if (!flush_range(pt.cpu, mmu::kPtBytes)) return false;

    if (mmu::pd_index(kPdsCapVa) != 0u || mmu::pd_index(kPdsCsVa) != 0u) return false;
    if (halt.pages) wr64(d.mmu_pds_pt, 0u, mmu::pte_entry(halt.pa, mmu::kPteSlcBypass));
    const uint32_t pds_pti = mmu::pt_index(kPdsCapVa);
    wr64(d.mmu_pds_pt, pds_pti * 8u, mmu::pte_entry(pds.pa, mmu::kPteSlcBypass));
    wr64(d.mmu_pds_pt, (pds_pti + 1u) * 8u, mmu::pte_entry(pds.pa + mmu::kPageSize, mmu::kPteSlcBypass));
    const uint32_t pdcs_pti = mmu::pt_index(kPdsCsVa);
    for (uint32_t i = 0; i < pdcs.pages; ++i)
        wr64(d.mmu_pds_pt, (pdcs_pti + i) * 8u,
             mmu::pte_entry(pdcs.pa + uint64_t{i} * mmu::kPageSize, mmu::kPteSlcBypass));
    if (!flush_range(d.mmu_pds_pt, mmu::kPtBytes)) return false;

    if (mmu::pd_index(kUscCapVa) != 0u || mmu::pd_index(kUscCsVa) != 0u) return false;
    wr64(d.mmu_usc_pt, 0u, mmu::pte_entry(usc_static.pa, mmu::kPteSlcBypass));
    const uint32_t usc_pti = mmu::pt_index(kUscCapVa);
    wr64(d.mmu_usc_pt, usc_pti * 8u, mmu::pte_entry(usc.pa, mmu::kPteSlcBypass));
    wr64(d.mmu_usc_pt, (usc_pti + 1u) * 8u, mmu::pte_entry(usc.pa + mmu::kPageSize, mmu::kPteSlcBypass));
    wr64(d.mmu_usc_pt, mmu::pt_index(kUscCsVa) * 8u, mmu::pte_entry(usccs.pa, mmu::kPteSlcBypass));
    if (!flush_range(d.mmu_usc_pt, mmu::kPtBytes)) return false;

    return rt::mmu_sync_cache();
}

void fill_common_context(uint8_t* ctx, uint32_t ctl_off, uint32_t ccb_off, uint32_t state_off,
                         uint32_t dm, uint32_t id) {
    __builtin_memset(ctx, 0, fw::kFwCommonCtxSize);
    wr32(ctx, fw::kFwCommonCtxCcbCtl, aux_fw(ctl_off));
    wr32(ctx, fw::kFwCommonCtxCcb, aux_fw(ccb_off));
    wr32(ctx, fw::kFwCommonCtxState, aux_fw(state_off));
    wr32(ctx, fw::kFwCommonCtxFlags, 0);
    wr32(ctx, fw::kFwCommonCtxPriority, 1);
    wr32(ctx, fw::kFwCommonCtxPrioritySeq, 0);
    wr32(ctx, fw::kFwCommonCtxRFCmd, 0);
    wr32(ctx, fw::kFwCommonCtxMiscFlags, fw::kFwCommonCtxMiscHasDeferCount);
    wr32(ctx, fw::kFwCommonCtxDM, dm);
    wr64(ctx, fw::kFwCommonCtxRobustnessAddr, kGeneralVa + 0x2000ULL);
    wr32(ctx, fw::kFwCommonCtxMaxDeadline, fw::kFwMaxDeadlineMs);
    wr32(ctx, fw::kFwCommonCtxReadOffsetNeedsReset, 0);
    wr32(ctx, fw::kFwCommonCtxFWMemCtx, aux_fw(fw::kAuxFwMemCtx));
    wr32(ctx, fw::kFwCommonCtxServerID, id);
    wr32(ctx, fw::kFwCommonCtxPID, 1);
    wr32(ctx, fw::kFwCommonCtxGeomOOMDisabled, 0);
    __builtin_memcpy(ctx + fw::kFwCommonCtxProcName, "pvr-rogue", 9);
    wr32(ctx, fw::kFwCommonCtxDeferCount, 0);
}

void write_ccb_header(uint8_t* ccb, uint32_t off, uint32_t type, uint32_t payload) {
    wr32(ccb, off + fw::kFwCcbHeaderType, type);
    wr32(ccb, off + fw::kFwCcbHeaderSizeField, payload);
    wr32(ccb, off + fw::kFwCcbHeaderExtJobRef, 0);
    wr32(ccb, off + fw::kFwCcbHeaderIntJobRef, 0);
}

void write_update(uint8_t* ccb, uint32_t off, uint32_t ufo_off, uint32_t ufo_val) {
    write_ccb_header(ccb, off, fw::kFwCcbCmdUpdate, 8u);
    wr32(ccb, off + 0x10u + fw::kFwUfoAddr, aux_fw(ufo_off));
    wr32(ccb, off + 0x10u + fw::kFwUfoValue, ufo_val);
}

void setup_aux(const RogueDevice& d, const Dma& gen,
               const Target& tgt) {
    uint8_t* const aux = d.aux;
    constexpr uint32_t kZeroEnd = 0x1B800u;
    __builtin_memset(aux + kRenderCtxOff, 0, kZeroEnd - kRenderCtxOff);

    // Render context: TA common context, 3D common context, zeroed static state.
    uint8_t* const rc = aux + kRenderCtxOff;
    fill_common_context(rc, kTaCtlOff, kTaCcbOff, kTaStateOff, fw::kFwDmGeom, 2u);
    fill_common_context(rc + fw::kFwCommonCtxSize, k3dCtlOff, k3dCcbOff, k3dStateOff, fw::kFwDm3D, 3u);
    uint8_t* const st = rc + 0x160u;
    for (uint32_t core = 0; core < 2u; ++core) {
        uint8_t* const core_st = st + core * 0xb8u;
        // Each GEOM core needs its own VDM/TA context state buffers and a
        // valid VDM resume buffer (vendor allocates distinct 256-byte state
        // blocks; a zero resume address faults at VA 0 on context restore).
        const uint64_t vdm_base = kGenVdmStateVa + uint64_t{core} * 0x200ULL;
        const uint64_t vdm_resume = vdm_base + 0x100ULL;
        const uint64_t ta_base = kGenTaStateVa + uint64_t{core} * 0x100ULL;
        wr64(core_st, 0x00u, vdm_base);
        wr64(core_st, 0x08u, vdm_resume);
        wr64(core_st, 0x10u, ta_base);
        for (uint32_t slot = 0; slot < 2u; ++slot) {
            uint8_t* const cs = core_st + 0x18u + slot * 0x50u;
            wr64(cs, 0x00u, (uint64_t{cs::kSrStoreTask0Hi} << 32) | cs::kSrStoreTask0Lo);
            wr64(cs, 0x08u, cs::kSrStoreTask1);
            wr64(cs, 0x10u, (uint64_t{cs::kPtStoreStream2} << 32) | cs::kPtStoreStream1);
            wr64(cs, 0x18u, (uint64_t{cs::kSrLoadTask0Hi} << 32) | cs::kSrLoadTask0Lo);
            wr64(cs, 0x20u, cs::kSrLoadTask1);
            wr64(cs, 0x28u, (uint64_t{cs::kPtResumeStream2} << 32) | cs::kPtResumeStream1);
        }
    }

    wr32(aux, kTaCtlOff + fw::kFwCccbCtlWrapMask, fw::kAuxClientCcbBytes - 1u);
    wr32(aux, k3dCtlOff + fw::kFwCccbCtlWrapMask, fw::kAuxClientCcbBytes - 1u);

    for (uint32_t core = 0; core < 2u; ++core)
        wr64(aux, kTaStateOff + core * 0x28u + 8u, kGenCallStackVa + uint64_t{core} * 8u);

    // HWRTDATA.
    uint8_t* const hw = aux + kHwrtOff;
    wr64(hw, 0x000u, kGenMlistVa);
    wr32(hw, 0x044u, aux_fw(kHwrtCommonOff));
    wr32(hw, 0x048u, 0u);
    wr32(hw, 0x04cu, 0u);
    wr32(hw, 0x050u, aux_fw(kFreelistOff + 0u * 0x40u));
    wr32(hw, 0x054u, aux_fw(kFreelistOff + 1u * 0x40u));
    wr32(hw, 0x058u, aux_fw(kFreelistOff + 2u * 0x40u));
    wr64(hw, 0x068u, kGenVheapVa);
    wr32(hw, 0x070u + 0x08u, 0u);
    wr32(hw, 0x070u + 0x18u, 1u);
    wr64(hw, 0x090u, kGenTpcVa);
    wr64(hw, 0x098u, 0u);
    wr64(hw, 0x0a0u, kGenRgnVa);
    wr64(hw, 0x0a8u, 0u);

    // HWRTDATA_COMMON parameterized for the linear single-sample target.
    const MtileInfo m = mtile_info(tgt.width, tgt.height);
    uint8_t* const hc = aux + kHwrtCommonOff;
    wr32(hc, 0x004u, screen_pixel_max(tgt.width, tgt.height));
    wr64(hc, 0x008u, 0x88ULL);
    wr64(hc, 0x010u, 0x88ULL);
    wr32(hc, 0x018u, 0u);
    wr32(hc, 0x01cu, m.tpc_size);
    wr32(hc, 0x020u, m.te_screen);
    wr32(hc, 0x024u, m.mtile_stride);
    wr32(hc, 0x028u, 0u);
    wr32(hc, 0x02cu, m.te_mtile1);
    wr32(hc, 0x030u, m.te_mtile2);
    wr32(hc, 0x04cu, m.rgn_header_size);
    wr32(hc, 0x050u, m.isp_mtile_size);

    for (uint32_t i = 0; i < 3u; ++i) {
        uint8_t* const fls = aux + kFreelistOff + i * 0x40u;
        const uint64_t table_va = kFreelistTableVa + uint64_t{i} * mmu::kPageSize;
        const uint32_t pages = g_r.fl_count[i];
        wr64(fls, 0x00u, table_va);
        wr64(fls, 0x08u, table_va);
        wr32(fls, 0x10u, pages - 1u);
        wr32(fls, 0x14u, pages);
        wr32(fls, 0x18u, 0u);
        wr32(fls, 0x1cu, pages);
        wr32(fls, 0x20u, 0u);
        wr32(fls, 0x24u, 0u);
        wr32(fls, 0x28u, i);
        wr32(fls, 0x2cu, 0u);
        wr32(fls, 0x30u, 0u);
        wr32(fls, 0x34u, 0u);
        wr32(fls, 0x38u, 0u);
    }
    (void)gen;

    // TA CCB: CMDTA + UPDATE, 0x68 bytes.
    uint8_t* const ta_ccb = aux + kTaCcbOff;
    write_ccb_header(ta_ccb, 0u, fw::kFwCcbCmdGeom, cap::kCapCmdTa_size);
    __builtin_memcpy(ta_ccb + 0x10u, cap::kCapCmdTa, cap::kCapCmdTa_size);
    wr32(ta_ccb, 0x10u + 0x04u, aux_fw(kHwrtOff));
    wr32(ta_ccb, 0x10u + 0x24u, 0x00020000u);
    wr32(ta_ccb, 0x10u + 0x30u, 0x00000003u);
    write_update(ta_ccb, 0x10u + cap::kCapCmdTa_size, kTaUfoOff, kTaUfoVal);

    // 3D CCB: CMD3D + UPDATE, 0x168 bytes.
    uint8_t* const ccb3d = aux + k3dCcbOff;
    const uint32_t base = 0x10u;
    write_ccb_header(ccb3d, 0u, fw::kFwCcbCmd3D, cap::kCapCmd3d_size);
    __builtin_memcpy(ccb3d + base, cap::kCapCmd3d, cap::kCapCmd3d_size);
    wr32(ccb3d, base + 0x04u, aux_fw(kHwrtOff));
    wr32(ccb3d, base + 0x10u, 0x00001ff9u); // USC_PIXEL_OUTPUT_CTRL
    wr32(ccb3d, base + 0x28u, 0x00000300u); // ISP_BGOBJVALS: preserve background
    wr32(ccb3d, base + 0x30u, 0x80033000u); // ISP_CTL
    // PBE_WORD0/1 for the target address, format, stride and crop.
    const uint32_t stride_px = tgt.pitch / 4u;
    const uint64_t pbe0 = tgt.bgra ? pbe_word0_bgra8(stride_px) : pbe_word0_rgba8(stride_px);
    const uint64_t pbe1 = pbe_word1(tgt.width, tgt.height);
    wr64(ccb3d, base + 0x78u, pbe0);
    wr64(ccb3d, base + 0x80u, pbe1);
    if (tgt.depth_fmt != DepthFormat::kNone) {
        // RGXFWIF_3DREGISTERS: ISP_ZLSCTL at s3DRegs+0x50 (payload 0x60),
        // ISP_ZLOAD_STORE_BASE at payload 0x68.
        const uint32_t tx = (tgt.depth_width + 15u) / 16u;
        const uint32_t ty = (tgt.depth_height + 15u) / 16u;
        uint64_t zls = (uint64_t{tx - 1u} << 3u) | (uint64_t{ty - 1u} << 27u);
        uint32_t zfmt = 0u; // F32Z
        if (tgt.depth_fmt == DepthFormat::kZ24Unorm) zfmt = 1u;      // 24BITINT
        else if (tgt.depth_fmt == DepthFormat::kZ16Unorm) zfmt = 2u; // 16BITINT
        zls |= (uint64_t{zfmt} << 23u) | (uint64_t{zfmt} << 25u);
        zls |= (uint64_t{1} << 15u) | (uint64_t{1} << 19u); // zloaden/zstoreen
        zls |= (uint64_t{1} << 1u) | (uint64_t{1} << 2u);   // forcezload/forcezstore
        wr64(ccb3d, base + 0x60u, zls);
        wr64(ccb3d, base + 0x68u, tgt.depth_va);
        wr64(ccb3d, base + 0x70u, 0u);
        wr32(ccb3d, base + 0x130u, 0x00000080u); // RENDERFLAGS_DEPTHBUFFER
        wr32(ccb3d, base + 0x134u, 0u);
    }
    // Mirror PDS_PR_BGND into PDS_BGND for the minimal firmware path.
    __builtin_memcpy(ccb3d + base + 0x100u, ccb3d + base + 0x118u, 24u);
    write_update(ccb3d, 0x10u + cap::kCapCmd3d_size, k3dUfoOff, k3dUfoVal);
}

void copy_static_per_draw(const RogueDevice& d, const Dma& gen, const Dma& pds,
                          const Dma& usc, const Dma& pdcs, const Dma& usccs,
                          const Dma& halt, const Dma& usc_static) {
    (void)d;
    copy_blob(pds.cpu, 0u, pds.bytes(), cap::kCapPds, cap::kCapPds_size);
    copy_blob(usc.cpu, 0u, usc.bytes(), cap::kCapUsc, cap::kCapUsc_size);
    const uint32_t page_bytes = pdcs.pages * mmu::kPageSize / 4u;
    for (uint32_t i = 0; i < 4u; ++i) {
        const uint32_t* src = i == 0 ? cs::kSrStorePage : i == 1 ? cs::kSrLoadPage
                              : i == 2 ? cs::kPtStorePage : cs::kPtResumePage;
        const uint32_t n = i == 0 ? cs::kSrStorePage_len : i == 1 ? cs::kSrLoadPage_len
                             : i == 2 ? cs::kPtStorePage_len : cs::kPtResumePage_len;
        uint8_t* dst = pdcs.cpu + i * mmu::kPageSize;
        for (uint32_t j = 0; j < n && j < page_bytes; ++j) wr32(dst, j * 4u, src[j]);
    }
    __builtin_memcpy(usccs.cpu, cs::kUscStoreSr, sizeof(cs::kUscStoreSr));
    __builtin_memcpy(usccs.cpu + 0x400u, cs::kUscLoadSr, sizeof(cs::kUscLoadSr));
    __builtin_memset(gen.cpu + 0x2000u, 0, 8u);
    wr32(halt.cpu, 0x20u, 0xf4000002u);
    wr32(halt.cpu, 0x80u, 0xf4000002u);
    wr32(usc_static.cpu, 0x00u, 0x0580a044u);
    wr32(usc_static.cpu, 0x04u, 0xff000000u);
}

void store_pds_prog(uint8_t* pds, uint32_t off, const pds::Program& p, bool code_after_data = true) {
    for (uint32_t i = 0; i < p.data_words; ++i) wr32(pds, off + i * 4u, p.data[i]);
    if (code_after_data)
        for (uint32_t i = 0; i < p.code_words; ++i) wr32(pds, off + p.data_words * 4u + i * 4u, p.code[i]);
}

void program_cs_regs(const RogueDevice& d) {
    if (!d.mmio_va) return;
    auto* const mmio = reinterpret_cast<volatile uint8_t*>(d.mmio_va);
    auto wr32r = [&](uint32_t off, uint32_t v) {
        *reinterpret_cast<volatile uint32_t*>(mmio + off) = abi::cpu_to_le32(v);
    };
    auto wr64r = [&](uint32_t off, uint64_t v) {
        wr32r(off, static_cast<uint32_t>(v));
        wr32r(off + 4u, static_cast<uint32_t>(v >> 32));
    };
    wr64r(0x428u, kGenVdmStateVa);
    wr64r(0xcc0u, kGenTaStateVa);
    wr64r(0x438u, (uint64_t{cs::kSrStoreTask0Hi} << 32) | cs::kSrStoreTask0Lo);
    wr64r(0x440u, cs::kSrStoreTask1);
    wr64r(0x448u, (uint64_t{cs::kPtStoreStream2} << 32) | cs::kPtStoreStream1);
    wr64r(0x450u, (uint64_t{cs::kSrLoadTask0Hi} << 32) | cs::kSrLoadTask0Lo);
    wr64r(0x458u, cs::kSrLoadTask1);
    wr64r(0x460u, (uint64_t{cs::kPtResumeStream2} << 32) | cs::kPtResumeStream1);
    asm volatile("fence iorw, iorw" ::: "memory");
}

uint64_t read_cr64(const RogueDevice& d, uint32_t off) {
    auto* const mmio = reinterpret_cast<volatile uint8_t*>(d.mmio_va);
    return abi::le64_to_cpu(*reinterpret_cast<volatile uint64_t*>(mmio + off));
}

void log_rt(const char* what, uint32_t a = 0, uint32_t b = 0) {
    if (!g_r.ring) return;
    usr::KlogLine(*g_r.ring).s("[pvr-rogue] raster: ").s(what).s(" ").u(a).s(" ").u(b);
}

void dump_hwr_diag(abi::IoRing& ring, const RogueDevice& d) {
    uint8_t* const hwr = d.aux + fw::kAuxHwrInfoBuf;
    if (!flush_range(hwr, fw::kHwrInfoBufSize)) return;
    usr::KlogLine(ring).s("[pvr-rogue] raster hwr")
        .s(" wridx=").u(rd32(hwr, 2180u)).s(" cnt=").u(rd32(hwr, 2176u));
    for (uint32_t i = 0; i < 16u; ++i) {
        const uint32_t base = i * 136u;
        const uint32_t type = rd32(hwr, base + 72u);
        const uint32_t dm = rd32(hwr, base + 76u);
        const uint32_t num = rd32(hwr, base + 60u);
        if (type == 0u && dm == 0u && num == 0u) continue;
        usr::KlogLine(ring).s("[pvr-rogue] raster hwr[").u(i).s("]")
            .s(" num=").u(num).s(" dm=").u(dm).s(" type=").u(type)
            .s(" event=0x").x(rd32(hwr, base + 64u))
            .s(" rec=0x").x(rd32(hwr, base + 68u))
            .s(" d0=0x").x(rd32(hwr, base + 4u)).x(rd32(hwr, base + 0u))
            .s(" d1=0x").x(rd32(hwr, base + 12u)).x(rd32(hwr, base + 8u));
    }
}

bool kick_and_wait(abi::IoRing& ring, const RogueDevice& d, uint32_t ctx_fw,
                   uint32_t cw_off, uint32_t ufo_off, uint32_t ufo_val,
                   bool is_ta, const char* name) {
    wr32(d.aux, ufo_off, kUfoSentinel);
    if (!flush_range(d.aux + ufo_off, 4u)) return false;
    if (is_ta) program_cs_regs(d);
    rt::program_bases();
    const uint32_t resets_before = rogue_reset_count();
    uint8_t cmd[fw::kKccbCmdSize]{};
    wr32(cmd, 0, fw::kKccbCmdKick);
    wr32(cmd, fw::kKccbKickContextOffset, ctx_fw);
    wr32(cmd, fw::kKccbKickCwOffOffset, cw_off);
    wr32(cmd, fw::kKccbKickCwWrapOffset, fw::kAuxClientCcbBytes - 1u);
    wr32(cmd, fw::kKccbKickNumCleanupOffset, 1u);
    wr32(cmd, fw::kKccbKickCleanupOffset, aux_fw(kHwrtOff) + 0xc0u);
    uint32_t slot = 0, rtn = 0;
    const uint64_t pds_before_kick = read_cr64(d, fw::kRegPdsExecBase);
    if (!rogue_kccb_submit(ring, cmd, sizeof(cmd), 500u, &slot, &rtn)) {
        usr::KlogLine(ring).s("[pvr-rogue] raster ").s(name).s(" kick failed")
            .s(" slot=").u(slot).s(" rtn=0x").x(rtn);
        return false;
    }
    uint32_t ufo = 0, ms = 0;
    for (;;) {
        if (!flush_range(d.aux + ufo_off, 4u)) break;
        ufo = rd32(d.aux, ufo_off);
        if (ufo == ufo_val || ms >= 1000u) break;
        if ((ms % 100u) == 99u) usr::still_working(ring);
        usr::sleep_ms(ring, 1u);
        ++ms;
    }
    rogue_fwccb_drain(ring);
    const uint64_t pds_after_kick = read_cr64(d, fw::kRegPdsExecBase);
    const uint32_t resets_after = rogue_reset_count();
    if (resets_after != resets_before || ufo != ufo_val) {
        usr::KlogLine(ring).s("[pvr-rogue] raster ").s(name).s(" failed")
            .s(" slot=").u(slot).s(" rtn=0x").x(rtn)
            .s(" ufo=0x").x(ufo).s(" ms=").u(ms).s(" reset=").u(resets_after - resets_before);
        (void)flush_range(d.aux + kRenderCtxOff, 0x1B800u - kRenderCtxOff);
        uint8_t* const hw = d.aux + kHwrtOff;
        usr::KlogLine(ring).s("[pvr-rogue] raster diag")
            .s(" kickpds=0x").x(static_cast<uint32_t>(pds_before_kick >> 32))
            .x(static_cast<uint32_t>(pds_after_kick >> 32))
            .s(" hwflags=0x").x(rd32(hw, 0x48u)).s(" estate=").u(rd32(hw, 0x4cu))
            .s(" tac_rd=").u(rd32(d.aux, kTaCtlOff + 4u)).s(" tac_dep=").u(rd32(d.aux, kTaCtlOff + 8u))
            .s(" c3d_rd=").u(rd32(d.aux, k3dCtlOff + 4u)).s(" c3d_dep=").u(rd32(d.aux, k3dCtlOff + 8u));
        usr::KlogLine(ring).s("[pvr-rogue] raster cr post")
            .s(" pds=0x").x(static_cast<uint32_t>(read_cr64(d, fw::kRegPdsExecBase) >> 32))
            .x(static_cast<uint32_t>(read_cr64(d, fw::kRegPdsExecBase)))
            .s(" usc0=0x").x(static_cast<uint32_t>(read_cr64(d, fw::kRegUscCodeBase0) >> 32))
            .x(static_cast<uint32_t>(read_cr64(d, fw::kRegUscCodeBase0)));
        dump_hwr_diag(ring, d);
        return false;
    }
    // Wait for the firmware to consume the whole render-context CCB block
    // before reinitialising the render context for the next draw.
    const uint32_t ctl_off = is_ta ? kTaCtlOff : k3dCtlOff;
    bool ctl_done = false;
    for (uint32_t w = 0; w <= 200u; ++w) {
        if (!flush_range(d.aux + ctl_off, 16u)) break;
        const uint32_t ro = rd32(d.aux, ctl_off + fw::kFwCccbCtlReadOffset);
        const uint32_t dep = rd32(d.aux, ctl_off + fw::kFwCccbCtlDepOffset);
        if (ro == cw_off && dep == cw_off) {
            ctl_done = true;
            break;
        }
        usr::sleep_ms(ring, 1u);
    }
    if (!ctl_done) {
        const uint32_t ro = rd32(d.aux, ctl_off + fw::kFwCccbCtlReadOffset);
        const uint32_t dep = rd32(d.aux, ctl_off + fw::kFwCccbCtlDepOffset);
        usr::KlogLine(ring).s("[pvr-rogue] raster ").s(name).s(" ctl wait failed")
            .s(" ro=").u(ro).s(" dep=").u(dep).s(" want=").u(cw_off);
        return false;
    }
    // The firmware clears the PDS/USC execution-base CRs after its post-job
    // context restore; wait for that before the next host rewrite/reinit.
    if (d.mmio_va) {
        bool restored = false;
        for (uint32_t w = 0; w <= 200u; ++w) {
            if (read_cr64(d, fw::kRegPdsExecBase) == 0u &&
                read_cr64(d, fw::kRegUscCodeBase0) == 0u &&
                read_cr64(d, fw::kRegUscCodeBase1) == 0u &&
                read_cr64(d, fw::kRegUscCodeBase2) == 0u) {
                restored = true;
                break;
            }
            usr::sleep_ms(ring, 1u);
        }
        if (!restored)
            usr::KlogLine(ring).s("[pvr-rogue] raster ").s(name).s(" restore wait timeout");
    }
    // Let the post-job restore finish completely before the next job rewrites
    // the execution bases and render contexts.
    usr::sleep_ms(ring, 5u);
    return true;
}

uint32_t input_count(const usc::FragProgram& frag) {
    return frag.input_count ? frag.input_count : 1u;
}
uint32_t vertex_dwords(const usc::FragProgram& frag) { return 4u + 4u * input_count(frag); }
uint32_t vertex_stride(const usc::FragProgram& frag) { return vertex_dwords(frag) * 4u; }

void write_geometry(const Dma& vb, const Dma& ib, const gpu::sw::RasterVertex* vertices, uint32_t count,
                    const usc::FragProgram& frag, const float* extra) {
    const uint32_t stride = vertex_stride(frag);
    const uint32_t nin = input_count(frag);
    for (uint32_t i = 0; i < count; ++i) {
        const gpu::sw::RasterVertex& v = vertices[i];
        const uint32_t off = i * stride;
        wr32(vb.cpu, off + 0u, f32bits(v.x));
        wr32(vb.cpu, off + 4u, f32bits(v.y));
        wr32(vb.cpu, off + 8u, f32bits(v.z));
        wr32(vb.cpu, off + 12u, f32bits(v.inv_w));
        for (uint32_t j = 0; j < nin; ++j)
            for (uint32_t c = 0; c < 4u; ++c) {
                float val = 0.0f;
                if (j == 0u) val = v.value[c];
                else if (extra) val = extra[(size_t{i} * (nin - 1u) + (j - 1u)) * 4u + c];
                wr32(vb.cpu, off + (4u + 4u * j + c) * 4u, f32bits(val));
            }
        wr16(ib.cpu, i * 2u, static_cast<uint16_t>(i));
    }
}

void write_vdm(const Dma& gen, uint32_t index_count, const usc::FragProgram& frag) {
    const uint32_t dwords = vertex_dwords(frag);
    const uint32_t out_count = dwords + (frag.perspective ? 1u : 0u);
    uint32_t cam_size = 31u, max_inst = 16u;
    const uint32_t uvs = (out_count + 5u) * 4u;
    if (uvs < 14u * 4u) { cam_size = 31u; max_inst = 16u; }
    else if (uvs < 20u * 4u) { cam_size = 15u; max_inst = 16u; }
    else if (uvs < 28u * 4u) { cam_size = 11u; max_inst = 12u; }
    else if (uvs < 44u * 4u) { cam_size = 7u; max_inst = 8u; }
    else { cam_size = 7u; max_inst = 4u; }
    const uint32_t unified = (dwords + 3u) / 4u;
    const uint32_t w5 = (max_inst << 25u) | ((unified & 0x1ffu) << 10u) | (1u << 6u) | 2u;
    const uint32_t w[] = {
        0x00001302u, 0x00017004u,
        0x4c000000u | (cam_size << 7u), 0x00004400u, 0x00004420u,
        out_count,
        w5,
        (0x78020602u & ~0xffu) | (static_cast<uint32_t>(kGenIbVa >> 32) & 0xffu),
        static_cast<uint32_t>(kGenIbVa),
        index_count,
        0x00000302u, 0x00017050u,
        0xc0000000u,
    };
    for (uint32_t i = 0; i < 13u; ++i) wr32(gen.cpu, kGenVdmOff + i * 4u, w[i]);
}

uint64_t tex_image_word0(const Target& tgt) {
    const uint64_t swiz0 = tgt.bgra ? 2u : 0u;
    const uint64_t swiz1 = 1u;
    const uint64_t swiz2 = tgt.bgra ? 0u : 2u;
    const uint64_t swiz3 = 3u;
    return 4ull | (swiz3 << 5) | (swiz2 << 8) | (swiz1 << 11) | (swiz0 << 14) |
           (12ull << 27) | (uint64_t{tgt.width - 1u} << 34u) |
           (uint64_t{tgt.height - 1u} << 48u);
}

uint64_t tex_image_word1(const Target& tgt) {
    const uint64_t stride = tgt.pitch / 4u - 1u;
    const uint64_t addr_field = ((tgt.gpu_va >> 2u) & ((uint64_t{1} << 38u) - 1u)) << 16u;
    return (uint64_t{1} << 60u) | (uint64_t{1} << 59u) | addr_field | (stride & 0x7fffull);
}

void write_ppp(const Dma& gen, const Dma& pds, const Dma& usc,
               const Target& tgt, const usc::FragProgram& frag) {
    // Pixel-event / EOT target address in PDS data and USC code.
    wr32(pds.cpu, 0x08u, pbe_state_word0(tgt.gpu_va));
    wr32(pds.cpu, 0x0cu, pbe_state_word1(tgt.gpu_va));
    wr32(usc.cpu, 0x486u, pbe_state_word0(tgt.gpu_va));
    wr32(usc.cpu, 0x498u, pbe_state_word1(tgt.gpu_va));
    // Background/load-op texture state samples the target surface itself.
    wr64(usc.cpu, 0x550u, tex_image_word0(tgt));
    wr64(usc.cpu, 0x558u, tex_image_word1(tgt));
    // Vertex fetch points at the runtime vertex arena.
    store_pds_prog(pds.cpu, 0x400u, pds::vertex_passthrough(0x18000u, kGenVbVa, vertex_dwords(frag)));
    // Triangle pixel kick and non-perspective Gouraud coefficient program.
    store_pds_prog(pds.cpu, 0x0a0u, pds::pixel_kick(0x19000u, frag.temps));
    store_pds_prog(pds.cpu, 0x0d0u, pds::coeff_program(input_count(frag), frag.perspective));
    {
        const uint32_t nin = input_count(frag);
        const uint32_t dwords = vertex_dwords(frag);
        const uint32_t out_count = dwords + (frag.perspective ? 1u : 0u);
        uint8_t tail[32];
        for (uint32_t i = 0; i < sizeof(tail); ++i) tail[i] = usc.cpu[0x48u + i];
        uint8_t shader[384];
        uint32_t at = 0;
        for (uint32_t out = out_count; out-- > 2u;) {
            uint32_t vi = out;
            if (out <= 3u) vi = out;
            else if (frag.perspective) {
                if (out == 4u) vi = 3u;
                else vi = 4u + (out - 5u);
            } else vi = 4u + (out - 4u);
            static constexpr uint8_t kIns[12] = {0x66, 0x60, 0x08, 0x00, 0xd0, 0x3f, 0x87, 0x80, 0x04, 0, 0, 0};
            for (uint32_t i = 0; i < 12u; ++i) shader[at + i] = kIns[i];
            shader[at + 3] = static_cast<uint8_t>(out);
            shader[at + 7] = static_cast<uint8_t>(0x80u | (vi & 0x7fu));
            at += 12u;
        }
        for (uint32_t i = 0; i < sizeof(tail); ++i) shader[at + i] = tail[i];
        at += sizeof(tail);
        for (uint32_t i = 0; i < at; ++i) usc.cpu[i] = shader[i];
        (void)nin;
    }
    for (uint32_t i = 0; i < frag.bytes; ++i)
        usc.cpu[0x1000u + i] = frag.code[i];

    // PPP state (captured baseline patched for the 4-component varying and target).
    copy_blob(gen.cpu, kGenPppOff, 0x1000u, cap::kCapPpp, cap::kCapPpp_size);
    const uint32_t nin = input_count(frag);
    const uint32_t out_count = vertex_dwords(frag) + (frag.perspective ? 1u : 0u);
    const uint32_t niter = nin + (frag.perspective ? 1u : 0u);
    const uint32_t coeff_dwords = (2u * niter + 3u) & ~3u;
    const uint32_t pds_vary_field = coeff_dwords / 4u;
    const uint32_t coeff_regs = (frag.perspective ? 4u : 0u) + 16u * nin;
    const uint32_t usc_vary_field = (coeff_regs + 15u) / 16u;
    wr32(gen.cpu, kGenPppOff + 0x24u, ((pds_vary_field & 0x3fu) << 10u) |
                                      ((usc_vary_field & 0x3fu) << 4u));
    wr32(gen.cpu, kGenPppOff + 0x38u, out_count << 24u); // OUTPUT_SEL vtxsize
    wr32(gen.cpu, kGenPppOff + 0x3cu, out_count - 4u);   // TA_STATE_VARYING0 f32_linear
    // PPP state data starts at +0x04: header +0x04, ISPCTL +0x08,
    // front ISPA +0x0c, front ISPB +0x10, back ISPA +0x14, back ISPB +0x18.
    uint32_t ispa = 0x002e0000u; // ALWAYS, depth write disabled
    if (tgt.depth_fmt != DepthFormat::kNone && tgt.depth_test) {
        ispa = (uint32_t{tgt.depth_func & 7u} << 17u) |
               (tgt.depth_write ? 0u : (1u << 21u));
    }
    wr32(gen.cpu, kGenPppOff + 0x0cu, ispa);
    wr32(gen.cpu, kGenPppOff + 0x14u, ispa);
    const PppTerminate term = ppp_terminate(tgt.width, tgt.height);
    wr32(gen.cpu, kGenPppOff + 0x54u, term.word0);
    wr32(gen.cpu, kGenPppOff + 0x58u, term.word1);
}

bool flush_draw_resources(const RogueDevice& d, const Dma& gen, const Dma& vb, const Dma& ib,
                          const Dma& pds, const Dma& usc, const Dma& pdcs, const Dma& usccs,
                          const Dma& halt, const Dma& usc_static, uint32_t vertex_count, const usc::FragProgram& frag) {
    return flush_range(d.aux + kRenderCtxOff, 0x1B800u - kRenderCtxOff) &&
           flush_range(pds.cpu, pds.bytes()) &&
           flush_range(usc.cpu, usc.bytes()) &&
           flush_range(pdcs.cpu, pdcs.bytes()) &&
           flush_range(usccs.cpu, usccs.bytes()) &&
           flush_range(halt.cpu, halt.bytes()) &&
           flush_range(usc_static.cpu, 8u) &&
           flush_range(gen.cpu + 0x2000u, 8u) &&
           flush_range(gen.cpu + kGenVdmOff, 0x40u) &&
           flush_range(gen.cpu + kGenPppOff, 0x60u) &&
           flush_range(gen.cpu + kFreelistTableOff, 3u * mmu::kPageSize) &&
           flush_range(vb.cpu, vertex_count * vertex_stride(frag)) &&
           flush_range(ib.cpu, vertex_count * 2u);
}

} // namespace

bool init(abi::IoRing& ring) {
    if (g_r.ready) return true;
    if (g_r.hw_lost) return false;
    g_r = Runtime{};
    const RogueDevice* const d = rogue_device();
    if (!d || !d->aux) {
        log_rt("device not ready");
        return false;
    }
    if (!rt::init(ring) || !rt::ready()) {
        log_rt("rt not ready");
        return false;
    }
    g_r.ring = &ring;
    g_r.dev = d;
    bool ok = alloc_dma(ring, kGenPages, 0x7420u, g_r.gen) &&
              alloc_dma(ring, kGenVbPages, 0x742cu, g_r.vb) &&
              alloc_dma(ring, kGenIbPages, 0x742du, g_r.ib) &&
              alloc_dma(ring, kGenRgnPages, 0x742eu, g_r.rgn) &&
              alloc_dma(ring, kGenTpcPages, 0x742fu, g_r.tpc) &&
              alloc_dma(ring, 2u, 0x7421u, g_r.pds) &&
              alloc_dma(ring, 2u, 0x7422u, g_r.usc) &&
              alloc_dma(ring, 4u, 0x7429u, g_r.pdcs) &&
              alloc_dma(ring, 1u, 0x742au, g_r.usccs) &&
              alloc_dma(ring, 1u, 0x7423u, g_r.halt) &&
              alloc_dma(ring, 1u, 0x742bu, g_r.usc_static) &&
              alloc_dma(ring, 1u, 0x7424u, g_r.pd) &&
              alloc_dma(ring, 1u, 0x7425u, g_r.pt) &&
              alloc_freelist(ring, kLocalFreelistPages, 0x7430u, g_r.fl_chunks[0], g_r.fl_nchunks[0]) &&
              alloc_freelist(ring, kGlobalFreelistPages, 0x7440u, g_r.fl_chunks[1], g_r.fl_nchunks[1]) &&
              alloc_freelist(ring, kGlobalFreelistPages, 0x7450u, g_r.fl_chunks[2], g_r.fl_nchunks[2]);
    if (!ok) {
        log_rt("dma alloc failed");
        return false;
    }
    if (!map_region(*d, g_r.gen, g_r.vb, g_r.ib, g_r.rgn, g_r.tpc, g_r.pds, g_r.usc,
                    g_r.pdcs, g_r.usccs, g_r.halt, g_r.usc_static, g_r.pd, g_r.pt)) {
        log_rt("mmu map failed");
        return false;
    }
    // Populate the three PM freelist page tables and flush their backing pages.
    for (uint32_t i = 0; i < 3u; ++i) {
        uint8_t* const table = g_r.gen.cpu + kFreelistTableOff + i * mmu::kPageSize;
        __builtin_memset(table, 0, mmu::kPageSize);
        uint32_t n = 0;
        for (uint32_t c = 0; c < g_r.fl_nchunks[i]; ++c) {
            const Dma& dchunk = g_r.fl_chunks[i][c];
            for (uint32_t j = 0; j < dchunk.pages; ++j)
                wr32(table, n++ * 4u, static_cast<uint32_t>((dchunk.pa >> mmu::kPageShift) + j));
            if (!rt::flush_cpu(dchunk.cpu, dchunk.bytes())) {
                log_rt("freelist page flush failed");
                return false;
            }
        }
        g_r.fl_count[i] = n;
    }
    // Put the static capture (VDM state, etc.) and zeros on the device once.
    copy_blob(g_r.gen.cpu, kGenIdxOff, 0x1000u, cap::kCapIdx, cap::kCapIdx_size);
    copy_blob(g_r.gen.cpu, kGenVtxOff, 0x1000u, cap::kCapVtx, cap::kCapVtx_size);
    __builtin_memset(g_r.gen.cpu + kGenVdmOff, 0, 0x10000u);
    copy_blob(g_r.gen.cpu, kGenPppOff, 0x1000u, cap::kCapPpp, cap::kCapPpp_size);
    __builtin_memset(g_r.gen.cpu + 0x2000u, 0, 8u);
    if (!rt::flush_cpu(g_r.gen.cpu, g_r.gen.bytes())) {
        log_rt("gen flush failed");
        return false;
    }
    // The GPU SLC is not coherent with CPU writes and is virtually indexed
    // across context switches (BXE-4-32 SLC_VIVT).  Invalidate it together
    // with the MMU caches before the first render job; otherwise stale SLC
    // lines from a previous service load can feed zeros to the PDS fetch.
    const bool slc_ok = rt::slc_flush_inval();
    const bool mmu_ok = rt::mmu_sync_cache();
    if (!slc_ok || !mmu_ok) {
        log_rt("slc/mmu sync failed", slc_ok ? 1u : 0u, mmu_ok ? 1u : 0u);
        return false;
    }
    g_r.ready = true;
    return true;
}

bool ready() { return g_r.ready && !g_r.hw_lost; }
bool lost() { return g_r.hw_lost; }
uint32_t max_pitch_pixels() { return 1u << 16u; }

bool submit(const Target& tgt, const usc::FragProgram& frag,
            const gpu::sw::RasterVertex* vertices, uint32_t vertex_count,
            const float* extra_inputs) {
    if (!ready() || !g_r.dev || !g_r.ring || !vertices) return false;
    abi::IoRing& ring = *g_r.ring;
    if (vertex_count == 0 || vertex_count > kMaxVertices || (vertex_count % 3u) != 0u) return false;
    if (tgt.width == 0 || tgt.height == 0 || tgt.width > 4096u || tgt.height > 4096u) return false;
    if (tgt.pitch == 0 || (tgt.pitch & 7u) != 0u || tgt.pitch < tgt.width * 4u) return false;
    if ((tgt.gpu_va & 3u) != 0u || (tgt.gpu_va >> 40) != 0u) return false;
    if (frag.bytes == 0 || frag.bytes > usc::FragProgram::kMaxBytes) return false;
    if (tgt.depth_fmt != DepthFormat::kNone) {
        if (!tgt.depth_test) return false;
        if ((tgt.depth_va & 15u) != 0u || (tgt.depth_va >> 40) != 0u) return false;
        if (tgt.depth_width == 0 || tgt.depth_height == 0 ||
            tgt.depth_width > 4096u || tgt.depth_height > 4096u) return false;
        if ((tgt.depth_width & 15u) != 0u || (tgt.depth_height & 15u) != 0u) return false;
        const uint32_t dbpp = tgt.depth_fmt == DepthFormat::kZ16Unorm ? 2u : 4u;
        if (tgt.depth_pitch != tgt.depth_width * dbpp) return false;
        if (tgt.depth_width != tgt.width || tgt.depth_height != tgt.height) return false;
        if ((tgt.gpu_va & 3u) == 0u && tgt.depth_va == tgt.gpu_va) return false;
    }
    const RogueDevice& d = *g_r.dev;
    const uint64_t target_bytes = uint64_t{tgt.pitch} * tgt.height;

    const MtileInfo mi = mtile_info(tgt.width, tgt.height);
    const uint32_t rgn_bytes = align_up((2u * mi.mtile_x1) * (2u * mi.mtile_y1) * 6u, 64u);
    const uint32_t tpc_bytes = mi.tpc_size;
    if (rgn_bytes > g_r.rgn.bytes() || tpc_bytes > g_r.tpc.bytes()) {
        log_rt("target buffers too small", rgn_bytes, tpc_bytes);
        return false;
    }
    copy_static_per_draw(d, g_r.gen, g_r.pds, g_r.usc, g_r.pdcs, g_r.usccs,
                         g_r.halt, g_r.usc_static);
    setup_aux(d, g_r.gen, tgt);
    write_ppp(g_r.gen, g_r.pds, g_r.usc, tgt, frag);
    const uint32_t vstride = vertex_stride(frag);
    if (input_count(frag) > 1u && !extra_inputs) return false;
    if (static_cast<uint64_t>(vertex_count) * vstride > g_r.vb.bytes()) return false;
    write_vdm(g_r.gen, vertex_count, frag);
    write_geometry(g_r.vb, g_r.ib, vertices, vertex_count, frag, extra_inputs);
    __builtin_memset(g_r.rgn.cpu, 0, rgn_bytes);
    __builtin_memset(g_r.tpc.cpu, 0, tpc_bytes);
    if (!flush_range(g_r.rgn.cpu, rgn_bytes) || !flush_range(g_r.tpc.cpu, tpc_bytes)) {
        log_rt("target buffer flush failed");
        ++g_r.failures;
        g_r.hw_lost = true;
        return false;
    }
    if (!flush_draw_resources(d, g_r.gen, g_r.vb, g_r.ib, g_r.pds, g_r.usc, g_r.pdcs, g_r.usccs,
                              g_r.halt, g_r.usc_static, vertex_count, frag)) {
        log_rt("resource flush failed");
        ++g_r.failures;
        g_r.hw_lost = true;
        return false;
    }
    // Callers flush CPU-written ranges before submitting (host_to_gpu targets
    // are written by the GPU through SLC-bypassing PTEs); CPU visibility of
    // the results is established by the pipe resolve hook on readback.
    (void)target_bytes;
    if (!rt::slc_flush_inval()) {
        log_rt("SLC flush/inval failed");
        ++g_r.failures;
        g_r.hw_lost = true;
        return false;
    }
    const bool ok_ta = kick_and_wait(ring, d, aux_fw(kRenderCtxOff), 0x68u,
                                     kTaUfoOff, kTaUfoVal, true, "ta");
    if (!ok_ta) {
        ++g_r.failures;
        g_r.hw_lost = true;
        return false;
    }
    const bool ok_3d = kick_and_wait(ring, d, aux_fw(kRenderCtxOff + fw::kFwCommonCtxSize), 0x168u,
                                     k3dUfoOff, k3dUfoVal, false, "3d");
    if (!ok_3d) {
        ++g_r.failures;
        g_r.hw_lost = true;
        return false;
    }
    ++g_r.draws;
    return true;
}

uint32_t draw_count() { return g_r.draws; }
uint32_t failure_count() { return g_r.failures; }

bool selftest(abi::IoRing& ring) {
    if (!init(ring)) return false;
    gpu::shader::Module m;
    m.stage = gpu::shader::Stage::kFragment;
    const uint32_t in = m.input(gpu::shader::Sem::kColor, 0);
    const uint32_t out = m.output(gpu::shader::Sem::kColor, 0);
    m.emit(gpu::shader::Op::kMov, gpu::shader::odst(out), gpu::shader::isrc(in));
    usc::FragProgram frag{};
    if (!usc::compile_fragment(m, frag)) {
        log_rt("selftest shader compile failed");
        return false;
    }

    const uint32_t bytes = 128u * 64u * 4u; // 32 KiB
    uint64_t off = 0;
    uint8_t* cpu = nullptr;
    if (!rt::sys_take(bytes, off, cpu)) {
        log_rt("selftest sys_take failed");
        return false;
    }
    uint64_t gva = 0;
    if (!rt::host_to_gpu(reinterpret_cast<uintptr_t>(cpu), bytes, gva)) {
        log_rt("selftest host_to_gpu failed");
        rt::sys_give(off);
        return false;
    }

    gpu::sw::RasterVertex verts[6]{};
    const float p1[3][2] = {{2, 2}, {14, 2}, {8, 14}};
    const float c1[3][4] = {{1, 0, 0, 1}, {0, 1, 0, 1}, {0, 0, 1, 1}};
    const float p2[3][2] = {{20, 2}, {30, 2}, {25, 12}};
    const float c2[3][4] = {{0, 0.5f, 0, 0.5f}, {0, 0.5f, 0, 0.5f}, {0, 0.5f, 0, 0.5f}};
    for (uint32_t t = 0; t < 2u; ++t) {
        for (uint32_t k = 0; k < 3u; ++k) {
            gpu::sw::RasterVertex& v = verts[t * 3u + k];
            v.x = (t ? p2 : p1)[k][0];
            v.y = (t ? p2 : p1)[k][1];
            v.z = t ? 0.5f : 1.0f;
            v.inv_w = 1.0f;
            for (uint32_t c = 0; c < 4u; ++c) v.value[c] = (t ? c2 : c1)[k][c];
        }
    }

    struct Case {
        uint32_t w, h, pitch_px;
        bool bgra;
        uint32_t p88, p42, p25_4;
    };
    const Case cases[] = {
        {40u, 24u, 48u, true, 0xff404080u, 0xffd42b00u, 0x80008000u},
        {32u, 16u, 32u, false, 0xff804040u, 0xff002bd4u, 0x80008000u},
        {100u, 60u, 104u, true, 0xff404080u, 0xffd42b00u, 0x80008000u},
    };
    bool ok = true;
    for (uint32_t ci = 0; ci < sizeof(cases) / sizeof(cases[0]); ++ci) {
        const Case& c = cases[ci];
        const uint64_t tbytes = uint64_t{c.pitch_px} * 4u * c.h;
        volatile uint32_t* px = reinterpret_cast<volatile uint32_t*>(cpu);
        for (uint32_t i = 0; i < bytes / 4u; ++i) px[i] = 0xA1B2C3D4u;
        asm volatile("fence iorw, iorw" ::: "memory");
        (void)rt::flush_gpu_range(gva, c.pitch_px * 4u * c.h);
        Target tgt{gva, c.w, c.h, c.pitch_px * 4u, c.bgra};
        const bool sub = submit(tgt, frag, verts, 6u);
        (void)rt::flush_gpu_range(gva, c.pitch_px * 4u * c.h);
        const auto at = [&](uint32_t x, uint32_t y) {
            return px[uint32_t{y} * c.pitch_px + x];
        };
        const uint32_t v00 = at(0, 0), v88 = at(8, 8), v42 = at(4, 2), v254 = at(25, 4);
        const uint32_t v_other = at(c.w - 1u, c.h - 1u);
        const bool good = sub && v00 == 0xA1B2C3D4u && v_other == 0xA1B2C3D4u &&
                          v88 == c.p88 && v42 == c.p42 && v254 == c.p25_4;
        usr::KlogLine(ring).s("[pvr-rogue] raster case=").u(ci)
            .s(sub ? " sub=ok" : " sub=fail")
            .s(" w=").u(c.w).s(" h=").u(c.h).s(" pitch=").u(c.pitch_px)
            .s(c.bgra ? " bgra" : " rgba")
            .s(" p00=0x").x(v00).s(" p88=0x").x(v88).s(" p42=0x").x(v42)
            .s(" p254=0x").x(v254).s(" other=0x").x(v_other)
            .s(good ? " ok" : " BAD");
        if (!good) ok = false;
        if (g_r.hw_lost) break;
        (void)tbytes;
    }
    rt::sys_give(off);

    // Larger target: a small quad followed by a full-screen quad.
    {
        const uint32_t W = 1280u, H = 1024u, pitch = W * 4u;
        const uint32_t bytes = pitch * H;
        uint64_t off2 = 0;
        uint8_t* cpu2 = nullptr;
        uint64_t gva2 = 0;
        bool bigok = rt::sys_take(bytes, off2, cpu2) &&
                     rt::host_to_gpu(reinterpret_cast<uintptr_t>(cpu2), bytes, gva2);
        if (bigok) {
            volatile uint32_t* px = reinterpret_cast<volatile uint32_t*>(cpu2);
            for (uint32_t i = 0; i < bytes / 4u; ++i) px[i] = 0xA1B2C3D4u;
            asm volatile("fence iorw, iorw" ::: "memory");
            (void)rt::flush_gpu_range(gva2, bytes);
            Target tgt{gva2, W, H, pitch, true};
            const bool s1 = submit(tgt, frag, verts, 6u);
            (void)rt::flush_gpu_range(gva2, bytes);
            const bool p1ok = s1 && px[8u * W + 8u] == 0xff404080u;
            usr::KlogLine(ring).s("[pvr-rogue] raster big small=")
                .s(s1 ? "ok" : "fail").s(" px=0x").x(px[8u * W + 8u]);
            gpu::sw::RasterVertex full[6]{};
            const float p3[6][2] = {{0, 0}, {float(W), 0}, {0, float(H)},
                                    {float(W), 0}, {float(W), float(H)}, {0, float(H)}};
            for (uint32_t i = 0; i < 6u; ++i) {
                full[i].x = p3[i][0]; full[i].y = p3[i][1]; full[i].z = 1.0f; full[i].inv_w = 1.0f;
                full[i].value[0] = 0; full[i].value[1] = 0.5f; full[i].value[2] = 0; full[i].value[3] = 0.5f;
            }
            const bool s2 = submit(tgt, frag, full, 6u);
            (void)rt::flush_gpu_range(gva2, bytes);
            const bool p2ok = s2 && px[512u * W + 640u] == 0x80008000u;
            usr::KlogLine(ring).s("[pvr-rogue] raster big full=")
                .s(s2 ? "ok" : "fail").s(" px=0x").x(px[512u * W + 640u])
                .s(" small=").s(p1ok ? "ok" : "fail");
            if (!p1ok || !p2ok) ok = false;
            rt::sys_give(off2);
        } else {
            usr::KlogLine(ring).s("[pvr-rogue] raster big alloc failed");
            ok = false;
        }
    }
    // Depth test/write on a 64x64 Z24S8 target (depth in the low 24 bits).
    {
        const uint32_t W = 64u, H = 64u, pitch = W * 4u;
        const uint32_t half = pitch * H;
        uint64_t offd = 0;
        uint8_t* cpud = nullptr;
        uint64_t gvad = 0;
        bool dok = rt::sys_take(half * 2u, offd, cpud) &&
                   rt::host_to_gpu(reinterpret_cast<uintptr_t>(cpud), half * 2u, gvad);
        if (dok) {
            volatile uint32_t* pxs = reinterpret_cast<volatile uint32_t*>(cpud);
            volatile uint32_t* dps = reinterpret_cast<volatile uint32_t*>(cpud + half);
            for (uint32_t i = 0; i < W * H; ++i) {
                pxs[i] = 0xA1B2C3D4u;
                dps[i] = 0x5AFFFFFFu; // depth 1.0, stencil marker
            }
            asm volatile("fence iorw, iorw" ::: "memory");
            (void)rt::flush_gpu_range(gvad, half * 2u);
            gpu::sw::RasterVertex dv[3]{};
            const float dp[3][2] = {{8, 8}, {56, 8}, {32, 56}};
            auto draw_depth = [&](float z, const float c[4]) {
                for (uint32_t k = 0; k < 3u; ++k) {
                    dv[k].x = dp[k][0]; dv[k].y = dp[k][1];
                    dv[k].z = z; dv[k].inv_w = 1.0f;
                    for (uint32_t j = 0; j < 4u; ++j) dv[k].value[j] = c[j];
                }
                Target dt{gvad, W, H, pitch, true};
                dt.depth_va = gvad + half;
                dt.depth_width = W; dt.depth_height = H; dt.depth_pitch = pitch;
                dt.depth_fmt = DepthFormat::kZ24Unorm;
                dt.depth_test = true; dt.depth_write = true; dt.depth_func = 1u; // LESS
                return submit(dt, frag, dv, 3u);
            };
            const float red[4] = {1, 0, 0, 1}, blue[4] = {0, 0, 1, 1}, green[4] = {0, 1, 0, 1}, white[4] = {1, 1, 1, 1};
            const bool s1 = draw_depth(0.5f, red);
            (void)rt::flush_gpu_range(gvad, half * 2u);
            const uint32_t p1 = pxs[32u * W + 32u], d1 = dps[32u * W + 32u];
            const bool s2 = draw_depth(0.75f, blue);
            (void)rt::flush_gpu_range(gvad, half * 2u);
            const uint32_t p2 = pxs[32u * W + 32u], d2 = dps[32u * W + 32u];
            const bool s3 = draw_depth(0.25f, green);
            (void)rt::flush_gpu_range(gvad, half * 2u);
            const uint32_t p3 = pxs[32u * W + 32u], d3 = dps[32u * W + 32u];
            gpu::sw::RasterVertex nv[3]{};
            for (uint32_t k = 0; k < 3u; ++k) {
                nv[k] = dv[k]; nv[k].z = 0.0f;
                for (uint32_t j = 0; j < 4u; ++j) nv[k].value[j] = white[j];
            }
            Target nt{gvad, W, H, pitch, true};
            nt.depth_va = gvad + half; nt.depth_width = W; nt.depth_height = H; nt.depth_pitch = pitch;
            nt.depth_fmt = DepthFormat::kZ24Unorm; nt.depth_test = true; nt.depth_write = true; nt.depth_func = 0u; // NEVER
            const bool s4 = submit(nt, frag, nv, 3u);
            (void)rt::flush_gpu_range(gvad, half * 2u);
            const uint32_t p4 = pxs[32u * W + 32u], d4 = dps[32u * W + 32u];
            const bool good = s1 && s2 && s3 && s4 &&
                              p1 == 0xffff0000u && (d1 & 0xffffffu) == 0x00800000u &&
                              p2 == 0xffff0000u && d2 == d1 &&
                              p3 == 0xff00ff00u && (d3 & 0xffffffu) == 0x00400000u &&
                              p4 == 0xff00ff00u && d4 == d3;
            uint32_t changed = 0, first_i = 0, first_v = 0;
            for (uint32_t i = 0; i < W * H; ++i)
                if (dps[i] != 0x5AFFFFFFu) { if (!changed) { first_i = i; first_v = dps[i]; } ++changed; }
            usr::KlogLine(ring).s("[pvr-rogue] raster depth=").s(good ? "ok" : "BAD")
                .s(" sub=").s(s1 ? "1" : "0").s(s2 ? "1" : "0").s(s3 ? "1" : "0")
                .s(" p1=0x").x(p1).s(" p2=0x").x(p2).s(" p3=0x").x(p3)
                .s(" d1=0x").x(d1).s(" d2=0x").x(d2).s(" d3=0x").x(d3)
                .s(" p4=0x").x(p4).s(" d4=0x").x(d4)
                .s(" chg=").u(changed).s(" fi=").u(first_i).s(" fv=0x").x(first_v);
            if (!good) ok = false;
            rt::sys_give(offd);
        } else {
            usr::KlogLine(ring).s("[pvr-rogue] raster depth alloc failed");
            ok = false;
        }
    }
    // Perspective-correct gradient and constant triangles.
    {
        const uint32_t W = 128u, H = 64u, pitch = W * 4u;
        const uint32_t bytes = pitch * H;
        uint64_t offp = 0; uint8_t* cpup = nullptr; uint64_t gvap = 0;
        if (rt::sys_take(bytes, offp, cpup) && rt::host_to_gpu(reinterpret_cast<uintptr_t>(cpup), bytes, gvap)) {
            volatile uint32_t* px = reinterpret_cast<volatile uint32_t*>(cpup);
            gpu::sw::RasterVertex pv[6]{};
            const float pp[6][2] = {{8,8},{56,8},{32,56},{72,4},{120,4},{96,48}};
            const float qq[6] = {1.0f,0.5f,0.25f,1.0f,0.5f,0.25f};
            const float vc[6][4] = {
                {1,0,0,1},{0,1,0,1},{0,0,1,1},
                {0.25f,0.5f,0.75f,1.0f},{0.25f,0.5f,0.75f,1.0f},{0.25f,0.5f,0.75f,1.0f}};
            for (uint32_t k = 0; k < 6u; ++k) {
                pv[k].x = pp[k][0]; pv[k].y = pp[k][1]; pv[k].z = 0.5f; pv[k].inv_w = qq[k];
                for (uint32_t j = 0; j < 4u; ++j) pv[k].value[j] = vc[k][j];
            }
            Target pt{gvap, W, H, pitch, true};
            usc::FragProgram pf{};
            if (!usc::compile_fragment(m, pf, true)) { ok = false; }
            for (uint32_t i = 0; i < W * H; ++i) px[i] = 0xA1B2C3D4u;
            asm volatile("fence iorw, iorw" ::: "memory");
            (void)rt::flush_gpu_range(gvap, bytes);
            const bool sub = submit(pt, pf, pv, 6u);
            (void)rt::flush_gpu_range(gvap, bytes);
            uint32_t nchg = 0, x0 = W, y0 = H, x1 = 0, y1 = 0;
            for (uint32_t y = 0; y < H; ++y)
                for (uint32_t x = 0; x < W; ++x)
                    if (px[y * W + x] != 0xA1B2C3D4u) {
                        if (x < x0) x0 = x; if (x > x1) x1 = x;
                        if (y < y0) y0 = y; if (y > y1) y1 = y;
                        ++nchg;
                    }
            const uint32_t pg = px[20u * W + 20u], pc = px[20u * W + 96u];
            auto close_px = [](uint32_t got, uint32_t want) {
                auto ch = [](uint32_t a, uint32_t b) { return a > b ? a - b : b - a; };
                return ch(got & 255u, want & 255u) <= 2u &&
                       ch((got >> 8) & 255u, (want >> 8) & 255u) <= 2u &&
                       ch((got >> 16) & 255u, (want >> 16) & 255u) <= 2u &&
                       ch(got >> 24, want >> 24) <= 2u;
            };
            const bool pgood = sub && close_px(pg, 0xffd51515u) && close_px(pc, 0xff4080bfu);
            usr::KlogLine(ring).s("[pvr-rogue] raster persp=").s(pgood ? "ok" : "BAD")
                .s(sub ? " sub=ok" : " sub=fail")
                .s(" grad=0x").x(pg).s(" want=0xffd51515")
                .s(" cnst=0x").x(pc).s(" wantc=0xff4080bf")
                .s(" n=").u(nchg).s(" bbox=").u(x0).s(",").u(y0).s("-").u(x1).s(",").u(y1);
            if (!pgood) ok = false;
            rt::sys_give(offp);
        } else { ok = false; }
    }
    // Two perspective varyings: input1 reverse basis, shader outputs input1.
    {
        gpu::shader::Module m2;
        m2.stage = gpu::shader::Stage::kFragment;
        const uint32_t i0 = m2.input(gpu::shader::Sem::kColor, 0);
        const uint32_t i1 = m2.input(gpu::shader::Sem::kTexCoord, 0);
        (void)i0;
        const uint32_t o2 = m2.output(gpu::shader::Sem::kColor, 0);
        m2.emit(gpu::shader::Op::kMov, gpu::shader::odst(o2), gpu::shader::isrc(i1));
        usc::FragProgram pf2{};
        const bool comp2 = usc::compile_fragment(m2, pf2, true) && pf2.input_count == 2u;
        if (!comp2) {
            usr::KlogLine(ring).s("[pvr-rogue] raster persp2=compile fail");
            ok = false;
        } else {
            const uint32_t W = 64u, H = 64u, pitch = W * 4u;
            const uint32_t bytes = pitch * H;
            uint64_t offp = 0; uint8_t* cpup = nullptr; uint64_t gvap = 0;
            if (rt::sys_take(bytes, offp, cpup) && rt::host_to_gpu(reinterpret_cast<uintptr_t>(cpup), bytes, gvap)) {
                volatile uint32_t* px = reinterpret_cast<volatile uint32_t*>(cpup);
                gpu::sw::RasterVertex pv[3]{};
                float extra[12]{};
                const float pp[3][2] = {{8,8},{56,8},{32,56}};
                const float qq[3] = {1.0f,0.5f,0.25f};
                const float v0c[3][4] = {{1,0,0,1},{0,1,0,1},{0,0,1,1}};
                const float v1c[3][4] = {{0,0,1,1},{1,0,0,1},{0,1,0,1}};
                for (uint32_t k = 0; k < 3u; ++k) {
                    pv[k].x = pp[k][0]; pv[k].y = pp[k][1]; pv[k].z = 0.5f; pv[k].inv_w = qq[k];
                    for (uint32_t c = 0; c < 4u; ++c) {
                        pv[k].value[c] = v0c[k][c];
                        extra[k * 4u + c] = v1c[k][c];
                    }
                }
                Target pt{gvap, W, H, pitch, true};
                for (uint32_t i = 0; i < W * H; ++i) px[i] = 0xA1B2C3D4u;
                asm volatile("fence iorw, iorw" ::: "memory");
                (void)rt::flush_gpu_range(gvap, bytes);
                const bool sub2 = submit(pt, pf2, pv, 3u, extra);
                (void)rt::flush_gpu_range(gvap, bytes);
                const uint32_t got2 = px[20u * W + 20u];
                auto close2 = [](uint32_t got, uint32_t want) {
                    auto ch = [](uint32_t a, uint32_t b) { return a > b ? a - b : b - a; };
                    return ch(got & 255u, want & 255u) <= 2u &&
                           ch((got >> 8) & 255u, (want >> 8) & 255u) <= 2u &&
                           ch((got >> 16) & 255u, (want >> 16) & 255u) <= 2u &&
                           ch(got >> 24, want >> 24) <= 2u;
                };
                const bool good2 = sub2 && close2(got2, 0xff1515d5u);
                usr::KlogLine(ring).s("[pvr-rogue] raster persp2=").s(good2 ? "ok" : "BAD")
                    .s(sub2 ? " sub=ok" : " sub=fail")
                    .s(" got=0x").x(got2).s(" want=0xff1515d5");
                if (!good2) ok = false;
                rt::sys_give(offp);
            } else { ok = false; }
        }
    }
    // Two non-perspective varyings: input1 reverse basis, screen-linear.
    {
        gpu::shader::Module m2n;
        m2n.stage = gpu::shader::Stage::kFragment;
        const uint32_t i0 = m2n.input(gpu::shader::Sem::kColor, 0);
        const uint32_t i1 = m2n.input(gpu::shader::Sem::kTexCoord, 0);
        (void)i0;
        const uint32_t o2 = m2n.output(gpu::shader::Sem::kColor, 0);
        m2n.emit(gpu::shader::Op::kMov, gpu::shader::odst(o2), gpu::shader::isrc(i1));
        usc::FragProgram pf2n{};
        const bool comp2n = usc::compile_fragment(m2n, pf2n, false) && pf2n.input_count == 2u;
        if (!comp2n) {
            usr::KlogLine(ring).s("[pvr-rogue] raster persp2n=compile fail");
            ok = false;
        } else {
            const uint32_t W = 64u, H = 64u, pitch = W * 4u;
            const uint32_t bytes = pitch * H;
            uint64_t offp = 0; uint8_t* cpup = nullptr; uint64_t gvap = 0;
            if (rt::sys_take(bytes, offp, cpup) && rt::host_to_gpu(reinterpret_cast<uintptr_t>(cpup), bytes, gvap)) {
                volatile uint32_t* px = reinterpret_cast<volatile uint32_t*>(cpup);
                gpu::sw::RasterVertex pv[3]{};
                float extra[12]{};
                const float pp[3][2] = {{8,8},{56,8},{32,56}};
                const float qq[3] = {1.0f,0.5f,0.25f};
                const float v0c[3][4] = {{1,0,0,1},{0,1,0,1},{0,0,1,1}};
                const float v1c[3][4] = {{0,0,1,1},{1,0,0,1},{0,1,0,1}};
                for (uint32_t k = 0; k < 3u; ++k) {
                    pv[k].x = pp[k][0]; pv[k].y = pp[k][1]; pv[k].z = 0.5f; pv[k].inv_w = qq[k];
                    for (uint32_t c = 0; c < 4u; ++c) {
                        pv[k].value[c] = v0c[k][c];
                        extra[k * 4u + c] = v1c[k][c];
                    }
                }
                Target pt{gvap, W, H, pitch, true};
                for (uint32_t i = 0; i < W * H; ++i) px[i] = 0xA1B2C3D4u;
                asm volatile("fence iorw, iorw" ::: "memory");
                (void)rt::flush_gpu_range(gvap, bytes);
                const bool sub2n = submit(pt, pf2n, pv, 3u, extra);
                (void)rt::flush_gpu_range(gvap, bytes);
                const uint32_t got2n = px[20u * W + 20u];
                auto close2n = [](uint32_t got, uint32_t want) {
                    auto ch = [](uint32_t a, uint32_t b) { return a > b ? a - b : b - a; };
                    return ch(got & 255u, want & 255u) <= 2u &&
                           ch((got >> 8) & 255u, (want >> 8) & 255u) <= 2u &&
                           ch((got >> 16) & 255u, (want >> 16) & 255u) <= 2u &&
                           ch(got >> 24, want >> 24) <= 2u;
                };
                const bool good2n = sub2n && close2n(got2n, 0xff20409fu);
                usr::KlogLine(ring).s("[pvr-rogue] raster persp2n=").s(good2n ? "ok" : "BAD")
                    .s(sub2n ? " sub=ok" : " sub=fail")
                    .s(" got=0x").x(got2n).s(" want=0xff20409f");
                if (!good2n) ok = false;
                rt::sys_give(offp);
            } else { ok = false; }
        }
    }
    if (!ok) g_r.hw_lost = true;
    usr::KlogLine(ring).s("[pvr-rogue] raster selftest=").s(ok ? "ok" : "fail")
        .s(" draws=").u(g_r.draws).s(" fail=").u(g_r.failures);
    return ok;
}

} // namespace pvr::rogue::raster
