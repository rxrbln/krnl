// RDNA register map per generation, absolute dword offsets from IP bases
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>

namespace fb::rdna {

// Registers whose offset or segment differ between GC 10.3 and GC 11
// (gc_10_3_0_offset.h, gc_11_0_0_offset.h). Queue and ring registers keep
// their segment 0 offsets and are addressed relative to Regs::gc.
struct Regs {
    uint32_t gc = 0, gc1 = 0;         // GC segments 0 and 1
    uint32_t grbm_gfx_cntl = 0, sh_mem_config = 0;
    uint32_t mec_cntl = 0, mec_halt = 0, mec_halted = 0, mec_run = 0; // GC 11: CP_MEC_RS64_CNTL
    uint32_t me_cntl = 0, me_halt = 0;
    uint32_t csib = 0;                // RLC_CSIB_ADDR_LO, then HI and LENGTH
    uint32_t rlc_boot = 0;            // RLC_RLCS_BOOTLOAD_STATUS
    uint32_t fb_base = 0, fb_top = 0, fb_offset = 0, sys_low = 0, sys_high = 0, context0 = 0;
    uint32_t gb_addr_config = 0, cp_stat = 0;
    uint32_t memsize = 0, doorbell_aper = 0, hdp_flush = 0, hdp_invalidate = 0; // 0: none
    uint32_t psp = 0;                 // MP0 C2PMSG_0
    uint32_t pcie_index = 0, pcie_data = 0; // NBIO RSMU_INDEX/DATA, GC 11 only
    uint32_t s2a_doorbell = 0;        // S2A_DOORBELL_ENTRY_0_CTRL, beyond the MMIO BAR

    constexpr uint32_t cp(uint32_t seg0_offset) const { return gc + seg0_offset; }
};

constexpr uint32_t kGc103Seg0 = 0x1260, kGc103Seg1 = 0xa000, kNbioSeg2 = 0xd20, kHdpSeg0 = 0xf20, kMp0Seg0 = 0x16000;

constexpr Regs gc103_regs(uint32_t gc0 = kGc103Seg0, uint32_t gc1 = kGc103Seg1,
                          uint32_t nbio2 = kNbioSeg2, uint32_t hdp0 = kHdpSeg0,
                          uint32_t mp0 = kMp0Seg0) {
    Regs r;
    r.gc = gc0;
    r.grbm_gfx_cntl = gc0 + 0xdc2;
    r.sh_mem_config = gc0 + 0x10ad;
    r.mec_cntl = gc0 + 0xf55;
    r.mec_halt = r.mec_halted = (1u << 30) | (1u << 28);
    r.me_cntl = gc0 + 0xf56;
    r.me_halt = (1u << 24) | (1u << 26) | (1u << 28);
    r.csib = gc1 + 0x4ca2;
    r.rlc_boot = gc1 + 0x4e8d;
    r.fb_base = gc0 + 0x16fc, r.fb_top = gc0 + 0x16fd, r.fb_offset = gc0 + 0x16e7;
    r.sys_low = gc0 + 0x1701, r.sys_high = gc0 + 0x1702, r.context0 = gc0 + 0x15fc;
    r.gb_addr_config = gc0 + 0x13de;
    r.cp_stat = gc0 + 0xf40;
    r.memsize = nbio2 + 0xc3, r.doorbell_aper = nbio2 + 0xc0, r.hdp_flush = nbio2 + 0xf7;
    r.hdp_invalidate = hdp0 ? hdp0 + 0xd1 : 0;
    r.psp = mp0 + 0x40;
    return r;
}

// GC 10.1 differs only in CP_MEC_CNTL among the registers used here.
constexpr Regs gc101_regs() {
    Regs r = gc103_regs();
    r.mec_cntl = kGc103Seg0 + 0xe2d;
    return r;
}

// GC 11.0, NBIO 4.3 and MP0 13.0 from discovered segment bases. HDP 6.0
// has no read cache invalidate register.
constexpr Regs gc11_regs(uint32_t gc0, uint32_t gc1, uint32_t nbio1, uint32_t nbio2, uint32_t nbio3, uint32_t mp0) {
    Regs r;
    r.gc = gc0, r.gc1 = gc1;
    r.grbm_gfx_cntl = gc1 + 0x900;
    r.sh_mem_config = gc1 + 0x9e4;
    r.mec_cntl = gc1 + 0x2904;
    // Halt with the pipes in reset and the instruction cache invalidated,
    // run with all four pipes active, as gfx_v11_0_cp_compute_enable.
    r.mec_halt = (1u << 30) | (15u << 16) | (1u << 4);
    r.mec_halted = 1u << 30;
    r.mec_run = 15u << 26;
    r.me_cntl = gc1 + 0x803;
    r.me_halt = (1u << 26) | (1u << 28);
    r.csib = gc1 + 0x987;
    r.rlc_boot = gc1 + 0x4e82;
    r.fb_base = gc0 + 0x1678, r.fb_top = gc0 + 0x1679, r.fb_offset = gc0 + 0x15a7;
    r.sys_low = gc0 + 0x167d, r.sys_high = gc0 + 0x167e, r.context0 = gc0 + 0x1688;
    r.gb_addr_config = gc0 + 0x13de;
    r.cp_stat = gc0 + 0xf40;
    r.memsize = nbio2 + 0xc3, r.doorbell_aper = nbio2 + 0xc0, r.hdp_flush = nbio2 + 0xf7;
    r.psp = mp0 + 0x40;
    r.pcie_index = nbio1, r.pcie_data = nbio1 + 1;
    r.s2a_doorbell = nbio3 + 0x4f7640;
    return r;
}

// GC 12.0 (RDNA 4: Navi 44 GC 12.0.0 / Navi 48 GC 12.0.1), NBIO 6.x and MP0 14.0
// from discovered segment bases. Shares RS64 CP/HQD layout with GC 11; HDP 7.0 has
// no read-cache invalidate register.
constexpr Regs gc12_regs(uint32_t gc0, uint32_t gc1, uint32_t nbio1, uint32_t nbio2, uint32_t nbio3, uint32_t mp0) {
    Regs r = gc11_regs(gc0, gc1, nbio1, nbio2, nbio3, mp0);
    return r;
}

} // namespace fb::rdna
