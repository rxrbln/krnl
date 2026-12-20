// PowerVR Rogue (BXE-4-32, JH7110) firmware image load and MIPS boot
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "abi/vdso.h"
#include "common/klog.h"
#include "common/read_all.h"
#include "common/ring_client.h"
#include "drivers/pvr-rogue/boot.h"
#include "drivers/pvr-rogue/fw_defs.h"
#include "drivers/pvr-rogue/fw_image.h"
#include "drivers/pvr-rogue/mmu.h"
#include "drivers/pvr-rogue/tri.h"
#include "drivers/pvr-rogue/rt.h"
#include "drivers/pvr-rogue/regs.h"

namespace pvr::rogue {

namespace {

const char* const kFwPaths[] = {
    "/lib/firmware/rgx.fw.36.50.54.182",
    "/fat/firmware/rgx.fw.36.50.54.182",
    "/fat/rgx.fw.36.50.54.182",
    "/ext2/lib/firmware/rgx.fw.36.50.54.182",
    "/ext2/firmware/rgx.fw.36.50.54.182",
    "/ext2/rgx.fw.36.50.54.182",
    "/lib/firmware/rgx.fw",
    "/fat/firmware/rgx.fw",
    "/fat/rgx.fw",
    "/ext2/rgx.fw",
};

const char* const kShaderPaths[] = {
    "/lib/firmware/rgx.sh.36.50.54.182",
    "/fat/firmware/rgx.sh.36.50.54.182",
    "/fat/rgx.sh.36.50.54.182",
    "/ext2/lib/firmware/rgx.sh.36.50.54.182",
    "/ext2/firmware/rgx.sh.36.50.54.182",
    "/ext2/rgx.sh.36.50.54.182",
    "/lib/firmware/rgx.sh",
    "/fat/firmware/rgx.sh",
    "/fat/rgx.sh",
    "/ext2/rgx.sh",
};

struct DmaBlock {
    uint8_t* va = nullptr;
    uint64_t pa = 0;
    uint32_t pages = 0;
    uint32_t bytes = 0;
};

// Boot allocations and shared interface pointers are kept for the runtime
// command/IRQ path after the firmware handshake.
struct BootRam {
    DmaBlock code{};
    DmaBlock data{};
    DmaBlock aux{};
    DmaBlock config{};
    DmaBlock pt_block{};
    DmaBlock shader_cli{};
    DmaBlock shader_usc{};
    DmaBlock mmu_pc{};
    DmaBlock mmu_pd{};
    DmaBlock mmu_pt{};
    DmaBlock test_buf{};
    DmaBlock pds_buf{};
    DmaBlock usc_eot{};
    DmaBlock mmu_pds_pd{};
    DmaBlock mmu_pds_pt{};
    DmaBlock mmu_usc_pd{};
    DmaBlock mmu_usc_pt{};
    uint8_t* kccb_ctl = nullptr;
    uint8_t* kccb = nullptr;
    uint8_t* kccb_rtn = nullptr;
    uint8_t* fwccb_ctl = nullptr;
    uint8_t* fwccb = nullptr;
    uintptr_t mmio_va = 0;
    uint32_t mmio_size = 0;
    uint32_t irq = 0;
    int32_t irq_claim_rc = -1;
    uint32_t fwccb_drained = 0;
    uint32_t stack_off = 0;
    uint32_t fw_reset_count = 0;
    bool booted = false;
};

BootRam g_ram{};

void put32(uint8_t* p, uint32_t off, uint32_t v) {
    v = abi::cpu_to_le32(v);
    __builtin_memcpy(p + off, &v, sizeof(v));
}

void put64(uint8_t* p, uint32_t off, uint64_t v) {
    v = abi::cpu_to_le64(v);
    __builtin_memcpy(p + off, &v, sizeof(v));
}

uint32_t get32(const uint8_t* p, uint32_t off) {
    uint32_t v = 0;
    __builtin_memcpy(&v, p + off, sizeof(v));
    return abi::le32_to_cpu(v);
}

uint32_t volatile_get32(const uint8_t* p, uint32_t off) {
    return abi::le32_to_cpu(*reinterpret_cast<volatile const uint32_t*>(p + off));
}

bool read_first(abi::IoRing& ring, const char* const* paths, size_t count,
                usr::Vec<char>& out, const char** used_path) {
    for (size_t i = 0; i < count; ++i) {
        if (usr::read_all(ring, paths[i], out)) {
            if (used_path) *used_path = paths[i];
            return true;
        }
    }
    return false;
}

bool alloc_dma(abi::IoRing& ring, DmaBlock& block, uint32_t pages, uint64_t tag) {
    uint64_t pa = 0;
    uint64_t va = 0;
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0,
                               pages * fw::kBlockSize, abi::kDmaWc, tag);
    q.aux[0] = reinterpret_cast<uintptr_t>(&pa);
    q.aux[1] = reinterpret_cast<uintptr_t>(&va);
    q.aux[2] = 0;
    const int32_t rc = usr::ring_call(ring, q);
    if (rc != 0 || pa == 0 || va == 0) return false;
    block.va = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(va));
    block.pa = pa;
    block.pages = pages;
    block.bytes = pages * fw::kBlockSize;
    return true;
}

bool flush_range(abi::IoRing& ring, const void* va, size_t bytes) {
    (void)ring;
    if (!va || bytes == 0) return true;
    // PVR DMA allocations are mapped uncached (kDmaWc); only order CPU writes.
    asm volatile("fence iorw, iorw" ::: "memory");
    return true;
}

bool load_shader_memory(abi::IoRing& ring, const uint8_t* data, size_t bytes,
                        const fw::ShaderHeader& hdr, BootStatus& st) {
    if (!data || bytes < hdr.size_client ||
        bytes - hdr.size_client < hdr.size_fragment) {
        return false;
    }
    // The DDK sizes the shared shader PMRs as (size / 4096) + 1 pages.
    const uint32_t cli_pages = (hdr.size_client / fw::kBlockSize) + 1u;
    const uint32_t usc_pages = (hdr.size_fragment / fw::kBlockSize) + 1u;
    if (cli_pages > abi::kDmaAllocMaxPages || usc_pages > abi::kDmaAllocMaxPages) {
        usr::KlogLine(ring).s("[pvr-rogue] shader memory: image too large")
            .s(" cli_pages=").u(cli_pages).s(" usc_pages=").u(usc_pages);
        return false;
    }
    DmaBlock cli{}, usc{};
    if (!alloc_dma(ring, cli, cli_pages, 0x7106) ||
        !alloc_dma(ring, usc, usc_pages, 0x7107)) {
        usr::KlogLine(ring).s("[pvr-rogue] shader memory: DMA allocation failed")
            .s(" cli_pages=").u(cli_pages).s(" usc_pages=").u(usc_pages);
        return false;
    }
    __builtin_memset(cli.va, 0, cli.bytes);
    __builtin_memset(usc.va, 0, usc.bytes);
    __builtin_memcpy(cli.va, data, hdr.size_client);
    __builtin_memcpy(usc.va, data + hdr.size_client, hdr.size_fragment);
    (void)flush_range(ring, cli.va, cli.bytes);
    (void)flush_range(ring, usc.va, usc.bytes);

    g_ram.shader_cli = cli;
    g_ram.shader_usc = usc;
    st.shader_cli_bytes = hdr.size_client;
    st.shader_usc_bytes = hdr.size_fragment;
    st.shader_cli_pages = cli_pages;
    st.shader_usc_pages = usc_pages;
    st.shader_cli_pa = cli.pa;
    st.shader_usc_pa = usc.pa;
    st.shader_mem_ok = true;
    return true;
}

struct Mmio {
    uintptr_t base;

    uint32_t rd32(uint32_t off) const {
        return abi::le32_to_cpu(*reinterpret_cast<volatile const uint32_t*>(base + off));
    }
    void wr32(uint32_t off, uint32_t v) const {
        *reinterpret_cast<volatile uint32_t*>(base + off) = abi::cpu_to_le32(v);
    }
    uint64_t rd64(uint32_t off) const {
        return abi::le64_to_cpu(*reinterpret_cast<volatile const uint64_t*>(base + off));
    }
    void wr64(uint32_t off, uint64_t v) const {
        *reinterpret_cast<volatile uint64_t*>(base + off) = abi::cpu_to_le64(v);
    }
};

void mmio_fence() {
    asm volatile("fence iorw, iorw" ::: "memory");
}

// Program the PDS/USC execution base registers.  The firmware's GPU init
// function writes them from SYSINIT sPDSExecBase/sUSCExecBase, but the TDM
// context switch/initial job leaves them cleared in this minimal bring-up, so
// they are restored before each TQ_3D kick.
void program_exec_bases(const Mmio& mmio) {
    mmio.wr64(fw::kRegPdsExecBase, fw::kPdsExecHeapBase);
    mmio.wr64(fw::kRegUscCodeBase0, fw::kUscExecHeapBase);
    mmio.wr64(fw::kRegUscCodeBase1, fw::kUscExecHeapBase);
    mmio.wr64(fw::kRegUscCodeBase2, fw::kUscExecHeapBase);
    mmio_fence();
}

void write_remap(const Mmio& mmio, uint32_t cfg1, uint32_t cfg2,
                 uint32_t phys_in, uint64_t phys_out) {
    mmio.wr64(cfg1, static_cast<uint64_t>(phys_in) | fw::kMipsRemapModeEnable);
    mmio.wr64(cfg2, (phys_out & fw::kMipsRemapAddrOutMask) | fw::kMipsRemapSegmentLog2);
}

void start_mips_gpu(abi::IoRing& ring, const Mmio& mmio, uint64_t boot_code_pa,
                    uint64_t boot_data_pa, uint64_t exception_code_pa) {
    // SYS_BUS_SECURE_RESET
    mmio.wr32(fw::kRegSysBusSecure, 0);
    (void)mmio.rd32(fw::kRegSysBusSecure);

    // Put everything into soft reset, then release Rascal/Dust, then
    // everything except the MIPS/Garten domain.
    mmio.wr64(fw::kRegSoftReset, fw::kSoftResetMask);
    (void)mmio.rd64(fw::kRegSoftReset);
    mmio.wr64(fw::kRegSoftReset, fw::kSoftResetMask ^ fw::kSoftResetRascalDusts);
    (void)mmio.rd64(fw::kRegSoftReset);
    mmio.wr64(fw::kRegSoftReset, fw::kSoftResetGarten);
    (void)mmio.rd64(fw::kRegSoftReset);

    // Force the GPU internal module clocks on (DDK leaves automatic clock
    // gating enabled, but the reset value on this SoC reads back zero).
    mmio.wr64(0x0000u, 0x5555550015155555ULL);
    const uint64_t clk_rb = mmio.rd64(0x0000u);
    const uint64_t clk_st = mmio.rd64(0x0008u);

    // SLC: PVR HASH1, preserve PSG hazard check, bypass burst combiner
    // because the BXE-4-32 SLC line is 512 bits (< 1024 bits).
    uint32_t slc = mmio.rd32(fw::kRegSlcCtrlMisc);
    slc = fw::kSlcCtrlMiscAddrDecodePvrHash1 |
          fw::kSlcCtrlMiscPsgHazard |
          fw::kSlcCtrlMiscBypassBurstCombiner;
    mmio.wr32(fw::kRegSlcCtrlMisc, slc);
    const uint32_t slc_rb = mmio.rd32(fw::kRegSlcCtrlMisc);
    usr::KlogLine(ring).s("[pvr-rogue] gpu clk_rb=0x")
        .x(static_cast<uint32_t>(clk_rb >> 32)).x(static_cast<uint32_t>(clk_rb))
        .s(" clk_st=0x").x(static_cast<uint32_t>(clk_st >> 32)).x(static_cast<uint32_t>(clk_st))
        .s(" slc=0x").x(slc_rb);

    // MIPS wrapper: 36-bit physical bus uses the register-bank virtual base.
    mmio.wr32(fw::kRegMipsWrapperConfig, fw::kMipsWrapperConfigValue);

    write_remap(mmio, fw::kRegMipsRemap1Cfg1, fw::kRegMipsRemap1Cfg2,
                fw::kMipsRemapBootPhysIn, boot_code_pa);
    // BRN 63553: 36-bit cores need a second boot remap so unmapped accesses
    // to PA 0 do not walk address 0.
    write_remap(mmio, fw::kRegMipsRemap5Cfg1, fw::kRegMipsRemap5Cfg2,
                0, boot_code_pa);
    write_remap(mmio, fw::kRegMipsRemap2Cfg1, fw::kRegMipsRemap2Cfg2,
                fw::kMipsRemapDataPhysIn, boot_data_pa);
    write_remap(mmio, fw::kRegMipsRemap3Cfg1, fw::kRegMipsRemap3Cfg2,
                fw::kMipsRemapCodePhysIn, exception_code_pa);

    mmio.wr64(fw::kRegGartenWrapperConfig, fw::kGartenIdleCtrlMeta);
    mmio.wr32(fw::kRegMipsDebugConfig, 0);

    // AXI-ACE Lite must be configured before the first BIF transaction.
    mmio.wr64(fw::kRegAxiAceLiteConfig, fw::kAxiAceLiteConfigValue);
    mmio_fence();

    // At least 16 cycles before releasing the FW processor.
    usr::sleep_ms(ring, 1);
    mmio.wr64(fw::kRegSoftReset, 0);
    (void)mmio.rd64(fw::kRegSoftReset);
    usr::sleep_ms(ring, 1);
}

bool wait_sysinit_flag(abi::IoRing& ring, const uint8_t* sysinit, uint32_t off,
                       uint32_t want, uint32_t timeout_ms, uint32_t step_ms,
                       uint32_t& last_value) {
    // Polling sysinit requires a cache clean+invalidate on every sample: the
    // U74 caches are not coherent with the GPU and the CPU has just written
    // this structure.
    uint32_t elapsed = 0;
    for (;;) {
        (void)flush_range(ring, sysinit + off, 4);
        last_value = volatile_get32(sysinit, off);
        if ((last_value & 0xFFu) == want) return true;
        if (elapsed >= timeout_ms) return false;
        usr::sleep_ms(ring, step_ms);
        elapsed += step_ms;
    }
}

bool clear_mips_irq(const Mmio& mmio) {
    if ((mmio.rd32(fw::kRegMipsIrqStatus) & 1u) == 0u) return false;
    mmio.wr32(fw::kRegMipsIrqClear, 1u);
    return true;
}

void fwccb_drain(abi::IoRing& ring) {
    if (!g_ram.fwccb_ctl || !g_ram.fwccb) return;
    (void)flush_range(ring, g_ram.fwccb_ctl, fw::kCcbCtlSize);
    const uint32_t write = volatile_get32(g_ram.fwccb_ctl, fw::kCcbCtlWriteOffset);
    const uint32_t read = volatile_get32(g_ram.fwccb_ctl, fw::kCcbCtlReadOffset);
    const uint32_t wrap = volatile_get32(g_ram.fwccb_ctl, fw::kCcbCtlWrapMask);
    const uint32_t cmd_size = volatile_get32(g_ram.fwccb_ctl, fw::kCcbCtlCmdSize);
    if (wrap != fw::kFwccbNumCmds - 1u || cmd_size != fw::kFwccbCmdSize) return;
    if (write == read) return;
    uint32_t slot = read;
    uint32_t count = 0;
    bool logged = false;
    while (slot != write && count < fw::kFwccbNumCmds) {
        uint8_t* const entry = g_ram.fwccb + slot * cmd_size;
        (void)flush_range(ring, entry, 4u);
        const uint32_t type = volatile_get32(entry, 0);
        if (!logged) {
            usr::KlogLine(ring).s("[pvr-rogue] fwccb cmd type=0x").x(type);
            logged = true;
        }
        if (type == 0x2ABC006Bu) { // RGXFWIF_FWCCB_CMD_UPDATE_STATS
            (void)flush_range(ring, entry, fw::kFwccbCmdSize);
            usr::KlogLine(ring).s("[pvr-rogue] fwccb stats")
                .s(" elem=").u(get32(entry, 8u)).s(" pid=").u(get32(entry, 12u))
                .s(" adj=").u(get32(entry, 16u));
        } else if (type == 0x2ABC0067u) { // RGXFWIF_FWCCB_CMD_FREELIST_GROW
            (void)flush_range(ring, entry, fw::kFwccbCmdSize);
            usr::KlogLine(ring).s("[pvr-rogue] fwccb flgrow")
                .s(" id=").u(get32(entry, 8u));
        }
        if (type == fw::kFwccbCmdContextResetNotification) {
            // RGXFWIF_FWCCB_CMD_CONTEXT_RESET_DATA starts at entry+8.
            ++g_ram.fw_reset_count;
            usr::KlogLine(ring).s("[pvr-rogue] fwccb ctxreset")
                .s(" id=").u(get32(entry, 8u + 0u))
                .s(" reason=").u(get32(entry, 8u + 4u))
                .s(" dm=").u(get32(entry, 8u + 8u))
                .s(" job=").u(get32(entry, 8u + 12u))
                .s(" flags=0x").x(get32(entry, 8u + 16u))
                .s(" pc=0x").x(get32(entry, 8u + 28u)).x(get32(entry, 8u + 24u))
                .s(" fault=0x").x(get32(entry, 8u + 36u)).x(get32(entry, 8u + 32u));
            (void)flush_range(ring, entry, fw::kFwccbCmdSize);
            usr::KlogLine(ring).s("[pvr-rogue] fwccb raw")
                .s(" w0=0x").x(get32(entry, 0u)).x(get32(entry, 4u))
                .s(" w1=0x").x(get32(entry, 8u)).x(get32(entry, 12u))
                .s(" w2=0x").x(get32(entry, 16u)).x(get32(entry, 20u))
                .s(" w3=0x").x(get32(entry, 24u)).x(get32(entry, 28u))
                .s(" w4=0x").x(get32(entry, 32u)).x(get32(entry, 36u))
                .s(" w5=0x").x(get32(entry, 40u)).x(get32(entry, 44u));
        }
        slot = (slot + 1u) & wrap;
        ++count;
    }
    put32(g_ram.fwccb_ctl, fw::kCcbCtlReadOffset, write);
    (void)flush_range(ring, g_ram.fwccb_ctl, fw::kCcbCtlSize);
    g_ram.fwccb_drained += count;
}

struct KccbResult {
    uint32_t slot = 0;
    uint32_t rtn = 0;
    uint32_t rd = 0;
    uint32_t wr = 0;
    uint32_t irq_polls = 0;
    uint32_t poll_ms = 0;
    bool consumed = false;
    bool ok = false;
    bool irq_fired = false;
};

KccbResult kccb_submit(abi::IoRing& ring, const uint8_t* cmd_data, uint32_t cmd_size,
                       uint32_t timeout_ms) {
    KccbResult out{};
    if (!g_ram.booted || !g_ram.kccb_ctl || !g_ram.kccb || !g_ram.kccb_rtn ||
        !cmd_data || cmd_size == 0 || cmd_size > fw::kKccbCmdSize) {
        return out;
    }
    const Mmio mmio{g_ram.mmio_va};
    (void)flush_range(ring, g_ram.kccb_ctl, fw::kCcbCtlSize);
    const uint32_t write_off = volatile_get32(g_ram.kccb_ctl, fw::kCcbCtlWriteOffset);
    const uint32_t read_off = volatile_get32(g_ram.kccb_ctl, fw::kCcbCtlReadOffset);
    const uint32_t wrap_mask = volatile_get32(g_ram.kccb_ctl, fw::kCcbCtlWrapMask);
    const uint32_t ctl_cmd_size = volatile_get32(g_ram.kccb_ctl, fw::kCcbCtlCmdSize);
    out.slot = write_off;
    out.wr = write_off;
    out.rd = read_off;
    if (wrap_mask != fw::kKccbNumCmds - 1u || ctl_cmd_size != fw::kKccbCmdSize) {
        usr::KlogLine(ring).s("[pvr-rogue] runtime: bad KCCB ctl")
            .s(" wrap=0x").x(wrap_mask).s(" cmd_size=").u(ctl_cmd_size);
        return out;
    }
    const uint32_t next = (write_off + 1u) & wrap_mask;
    if (next == read_off) {
        usr::KlogLine(ring).s("[pvr-rogue] runtime: KCCB full");
        return out;
    }
    uint8_t* const cmd = g_ram.kccb + write_off * ctl_cmd_size;
    __builtin_memset(cmd, 0, ctl_cmd_size);
    __builtin_memcpy(cmd, cmd_data, cmd_size);
    put32(g_ram.kccb_rtn, write_off * 4u, fw::kCcbRtnNoResponse);
    put32(g_ram.kccb_ctl, fw::kCcbCtlWriteOffset, next);
    (void)flush_range(ring, cmd, ctl_cmd_size);
    (void)flush_range(ring, g_ram.kccb_rtn + write_off * 4u, 4u);
    (void)flush_range(ring, g_ram.kccb_ctl, fw::kCcbCtlSize);
    out.wr = next;

    mmio_fence();
    mmio.wr32(fw::kRegMtsSchedule, fw::kMtsScheduleDmGp);
    (void)mmio.rd32(fw::kRegMtsSchedule);

    uint32_t elapsed = 0;
    bool irq_checked = false;
    {
        auto now_us = [&]() -> uint64_t {
            uint64_t us = 0;
            if (abi::vdso_monotonic_us(&us)) return us;
            return usr::clock_us(ring);
        };
        const uint64_t t0 = now_us();
        uint64_t last_progress = t0;
        uint64_t irq_wait_until = 0;
        for (;;) {
            (void)flush_range(ring, g_ram.kccb_rtn + write_off * 4u, 4u);
            out.rtn = volatile_get32(g_ram.kccb_rtn, write_off * 4u);
            (void)flush_range(ring, g_ram.kccb_ctl, fw::kCcbCtlSize);
            out.rd = volatile_get32(g_ram.kccb_ctl, fw::kCcbCtlReadOffset);
            const bool done = (out.rtn & fw::kKccbRtnCmdExecuted) || out.rd == next;
            const uint64_t now = now_us();
            if ((mmio.rd32(fw::kRegMipsIrqStatus) & 1u) != 0u) {
                // Leave the level asserted briefly so the PLIC can deliver it,
                // then consume the claim and clear the wrapper event.
                if (!irq_checked) {
                    irq_wait_until = now + 50u;
                    irq_checked = true;
                } else if (now >= irq_wait_until) {
                    if (g_ram.irq_claim_rc == 0) {
                        const int32_t p = usr::ring_call(ring, usr::make_sqe(
                            abi::OpCode::kIrqPoll, g_ram.irq, 0, 0, 0, 0x7212));
                        if (p > 0) {
                            ++out.irq_polls;
                            out.irq_fired = true;
                        }
                    }
                    (void)clear_mips_irq(mmio);
                }
            }
            if (done) {
                elapsed = static_cast<uint32_t>((now - t0) / 1000u);
                break;
            }
            if (now - t0 >= uint64_t{timeout_ms} * 1000u) {
                elapsed = timeout_ms;
                break;
            }
            if (now - last_progress >= 100000u) {
                last_progress = now;
                usr::still_working(ring);
            }
            asm volatile("" ::: "memory");
        }
    }
    out.poll_ms = elapsed;
    out.consumed = out.rd == next;
    // HEALTH_CHECK/MMUCACHE are fire-and-forget in the DDK: firmware may
    // advance the read offset without writing a return slot.
    out.ok = out.consumed || (out.rtn & fw::kKccbRtnCmdExecuted) != 0u;
    (void)clear_mips_irq(mmio);
    fwccb_drain(ring);
    return out;
}

void runtime_health_check(abi::IoRing& ring, BootStatus& st) {
    if (!g_ram.booted || !g_ram.kccb_ctl || !g_ram.kccb || !g_ram.kccb_rtn) return;
    const Mmio mmio{g_ram.mmio_va};

    st.irq_enable = mmio.rd32(fw::kRegMipsIrqEnable);
    st.mts_dm0_irq = mmio.rd32(fw::kRegMtsDm0InterruptEnable);
    st.irq_status_before = mmio.rd32(fw::kRegMipsIrqStatus);
    (void)clear_mips_irq(mmio);
    (void)flush_range(ring, g_ram.kccb_ctl, fw::kCcbCtlSize);
    (void)flush_range(ring, g_ram.kccb, fw::kKccbBytes);
    (void)flush_range(ring, g_ram.kccb_rtn, fw::kKccbRtnBytes);

    const int32_t claim_rc = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kIrqClaim, g_ram.irq, 0, 0, 0, 0x7200));
    st.irq_claim_rc = claim_rc;
    g_ram.irq_claim_rc = claim_rc;

    uint8_t cmd[fw::kKccbCmdSize]{};
    put32(cmd, 0, fw::kKccbCmdHealthCheck);
    const KccbResult res = kccb_submit(ring, cmd, sizeof(cmd), 500u);
    st.kccb_slot = res.slot;
    st.kccb_rtn = res.rtn;
    st.kccb_read_offset = res.rd;
    st.kccb_write_offset = res.wr;
    st.kccb_poll_ms = res.poll_ms;
    st.kccb_consumed = res.consumed;
    st.kccb_ok = res.ok;
    st.irq_fired = res.irq_fired;
    st.kccb_irq_polls = res.irq_polls;
    st.irq_status_after = mmio.rd32(fw::kRegMipsIrqStatus);

    usr::KlogLine(ring).s("[pvr-rogue] runtime irq=").u(g_ram.irq)
        .s(" claim=").s(claim_rc == 0 ? "ok" : "fail")
        .s(" enable=0x").x(st.irq_enable)
        .s(" mts_dm0=0x").x(st.mts_dm0_irq)
        .s(" irq_before=0x").x(st.irq_status_before)
        .s(" irq_after=0x").x(st.irq_status_after)
        .s(" health=").s(st.kccb_ok ? "ok" : "fail")
        .s(" consumed=").u(st.kccb_consumed ? 1u : 0u)
        .s(" slot=").u(st.kccb_slot)
        .s(" rtn=0x").x(st.kccb_rtn)
        .s(" rd=").u(st.kccb_read_offset)
        .s(" wr=").u(st.kccb_write_offset)
        .s(" fired=").u(st.irq_fired ? 1u : 0u)
        .s(" polls=").u(st.kccb_irq_polls)
        .s(" poll_ms=").u(st.kccb_poll_ms);
}

void runtime_phase2(abi::IoRing& ring, BootStatus& st) {
    if (!g_ram.booted || !g_ram.aux.va) return;
    uint8_t* const aux = g_ram.aux.va;

    // Fresh MMU-cache completion sync primitive.
    put32(aux, fw::kAuxMmuCacheSync, fw::kMmuCacheSyncInitial);
    (void)flush_range(ring, aux + fw::kAuxMmuCacheSync, 4u);

    DmaBlock pc{}, pd{}, pt{}, test{};
    if (!alloc_dma(ring, pc, 1u, 0x7111) ||
        !alloc_dma(ring, pd, 1u, 0x7112) ||
        !alloc_dma(ring, pt, 1u, 0x7113) ||
        !alloc_dma(ring, test, 1u, 0x7114)) {
        usr::KlogLine(ring).s("[pvr-rogue] phase2: page-table/test DMA allocation failed");
        return;
    }
    const bool aligned = (pc.pa & (fw::kBlockSize - 1u)) == 0 &&
                         (pd.pa & (fw::kBlockSize - 1u)) == 0 &&
                         (pt.pa & (fw::kBlockSize - 1u)) == 0 &&
                         (test.pa & (fw::kBlockSize - 1u)) == 0;
    const bool in_range = (pc.pa >> 40) == 0 && (pd.pa >> 40) == 0 &&
                          (pt.pa >> 40) == 0 && (test.pa >> 40) == 0 &&
                          (g_ram.shader_cli.pa >> 40) == 0 &&
                          (g_ram.shader_usc.pa >> 40) == 0;
    if (!aligned || !in_range) {
        usr::KlogLine(ring).s("[pvr-rogue] phase2: invalid DMA address/alignment");
        return;
    }
    __builtin_memset(pc.va, 0, pc.bytes);
    __builtin_memset(pd.va, 0, pd.bytes);
    __builtin_memset(pt.va, 0, pt.bytes);
    __builtin_memset(test.va, 0, test.bytes);
    for (uint32_t off = 0; off < test.bytes; off += 4u) {
        put32(test.va, off, 0x50565232u ^ off);
    }

    const uint32_t pc_i = mmu::pc_index(fw::kClientGpuVaBase);
    const uint32_t pd_i = mmu::pd_index(fw::kClientGpuVaBase);
    put32(pc.va, pc_i * 4u, mmu::pc_entry(pd.pa));
    put64(pd.va, pd_i * 8u, mmu::pd_entry(pt.pa));

    uint32_t mapped = 0;
    auto map_block = [&](const DmaBlock& b, uint64_t va) -> bool {
        if (b.va == nullptr || b.pages == 0) return true;
        for (uint32_t i = 0; i < b.pages; ++i) {
            const uint64_t page_va = va + static_cast<uint64_t>(i) * fw::kBlockSize;
            if (mmu::pc_index(page_va) != pc_i || mmu::pd_index(page_va) != pd_i) return false;
            const uint32_t pt_i = mmu::pt_index(page_va);
            const uint64_t pa = b.pa + static_cast<uint64_t>(i) * fw::kBlockSize;
            put64(pt.va, pt_i * 8u, mmu::pte_entry(pa, mmu::kPteSlcBypass));
            ++mapped;
        }
        return true;
    };
    if (!map_block(g_ram.shader_cli, fw::kClientGpuVaCli) ||
        !map_block(g_ram.shader_usc, fw::kClientGpuVaUsc) ||
        !map_block(test, fw::kClientGpuVaTest)) {
        usr::KlogLine(ring).s("[pvr-rogue] phase2: client GPU VA layout outside PD window");
        return;
    }

    // Firmware memory context (MIPS firmware address points into aux heap).
    __builtin_memset(aux + fw::kAuxFwMemCtx, 0, fw::kFwMemCtxSize);
    put64(aux, fw::kAuxFwMemCtx + fw::kFwMemCtxPcDevPAddr, pc.pa);
    put32(aux, fw::kAuxFwMemCtx + fw::kFwMemCtxPageCatBaseRegSet, fw::kFwMemCtxInvalidPcSet);
    put32(aux, fw::kAuxFwMemCtx + fw::kFwMemCtxFlags, 0);

    (void)flush_range(ring, pc.va, pc.bytes);
    (void)flush_range(ring, pd.va, pd.bytes);
    (void)flush_range(ring, pt.va, pt.bytes);
    (void)flush_range(ring, test.va, test.bytes);
    (void)flush_range(ring, aux + fw::kAuxFwMemCtx, fw::kFwMemCtxSize);
    usr::KlogLine(ring).s("[pvr-rogue] p2 memctx pcset=0x")
        .x(get32(aux, fw::kAuxFwMemCtx + fw::kFwMemCtxPageCatBaseRegSet))
        .s(" pc=0x").x(get32(aux, fw::kAuxFwMemCtx + 4u)).x(get32(aux, fw::kAuxFwMemCtx + 0u));

    g_ram.mmu_pc = pc;
    g_ram.mmu_pd = pd;
    g_ram.mmu_pt = pt;
    g_ram.test_buf = test;
    st.mmu_ready = true;
    st.mmu_mapped_pages = mapped;
    st.mmu_pc_pa = pc.pa;
    st.mmu_pd_pa = pd.pa;
    st.mmu_pt_pa = pt.pa;
    st.mmu_test_pa = test.pa;

    uint8_t cmd[fw::kKccbCmdSize]{};
    const uint32_t sync_fw = fw::kMipsHeapBase + fw::kAuxHeapOffset + fw::kAuxMmuCacheSync;
    put32(cmd, 0, fw::kKccbCmdMmucache);
    put32(cmd, fw::kKccbMmucacheFlagsOffset, fw::kKccbMmucacheFlagsAll);
    put32(cmd, fw::kKccbMmucacheSyncOffset, sync_fw);
    put32(cmd, fw::kKccbMmucacheUpdateOffset, fw::kMmuCacheSyncNext);
    const KccbResult res = kccb_submit(ring, cmd, sizeof(cmd), 500u);

    uint32_t sync_value = 0;
    uint32_t elapsed = 0;
    for (;;) {
        (void)flush_range(ring, aux + fw::kAuxMmuCacheSync, 4u);
        sync_value = volatile_get32(aux, fw::kAuxMmuCacheSync);
        if (sync_value == fw::kMmuCacheSyncNext || elapsed >= 500u) break;
        usr::sleep_ms(ring, 1u);
        ++elapsed;
    }
    st.mmu_cache_slot = res.slot;
    st.mmu_cache_rtn = res.rtn;
    st.mmu_cache_poll_ms = elapsed;
    st.mmu_cache_sync = sync_value;
    st.mmu_cache_consumed = res.consumed;
    st.mmu_cache_ok = sync_value == fw::kMmuCacheSyncNext;

    usr::KlogLine(ring).s("[pvr-rogue] phase2")
        .s(" shader_cli=").u(st.shader_cli_bytes).s("/").u(st.shader_cli_pages)
        .s(" shader_usc=").u(st.shader_usc_bytes).s("/").u(st.shader_usc_pages)
        .s(" mmu_pages=").u(st.mmu_mapped_pages)
        .s(" pc=0x").x(static_cast<uint32_t>(pc.pa >> 32), 8)
        .x(static_cast<uint32_t>(pc.pa), 8)
        .s(" cache=").s(st.mmu_cache_ok ? "ok" : "fail")
        .s(" sync=0x").x(sync_value, 8)
        .s(" consumed=").u(res.consumed ? 1u : 0u)
        .s(" slot=").u(res.slot)
        .s(" rtn=0x").x(res.rtn)
        .s(" rd=").u(res.rd)
        .s(" wr=").u(res.wr)
        .s(" poll_ms=").u(elapsed)
        .s(" submit_ms=").u(res.poll_ms);
}

void runtime_phase3(abi::IoRing& ring, BootStatus& st) {
    if (!g_ram.booted || !g_ram.aux.va || !st.mmu_ready) {
        usr::KlogLine(ring).s("[pvr-rogue] phase3: skipped")
            .s(" booted=").u(g_ram.booted ? 1u : 0u)
            .s(" aux=").u(g_ram.aux.va ? 1u : 0u)
            .s(" mmu=").u(st.mmu_ready ? 1u : 0u);
        return;
    }
    uint8_t* const aux = g_ram.aux.va;
    auto aux_fw = [](uint32_t off) -> uint32_t {
        return fw::kMipsHeapBase + fw::kAuxHeapOffset + off;
    };

    // Zero the context state and the client TDM/transfer context first.
    __builtin_memset(aux + fw::kAuxContextState, 0, fw::kAuxContextStateBytes);
    (void)flush_range(ring, aux + fw::kAuxContextState, fw::kAuxContextStateBytes);
    __builtin_memset(aux + fw::kAuxFwTdmCtx, 0, fw::kFwTdmCtxSize);
    __builtin_memset(aux + fw::kAuxClientCcb, 0, 0x40u);

    // Common transfer context (RGXFWIF_FWTRANSFERCONTEXT / sTQContext).
    uint8_t* const ctx = aux + fw::kAuxFwTdmCtx;
    put32(ctx, fw::kFwCommonCtxCcbCtl, aux_fw(fw::kAuxClientCcbCtl));
    put32(ctx, fw::kFwCommonCtxCcb, aux_fw(fw::kAuxClientCcb));
    put32(ctx, fw::kFwCommonCtxState, aux_fw(fw::kAuxContextState));
    put32(ctx, fw::kFwCommonCtxFlags, 0);
    put32(ctx, fw::kFwCommonCtxPriority, 1);
    put32(ctx, fw::kFwCommonCtxPrioritySeq, 0);
    put32(ctx, fw::kFwCommonCtxRFCmd, 0);
    put32(ctx, fw::kFwCommonCtxMiscFlags, fw::kFwCommonCtxMiscHasDeferCount);
    put32(ctx, fw::kFwCommonCtxDM, fw::kFwDm3D);
    put32(ctx, fw::kFwCommonCtxMaxDeadline, fw::kFwMaxDeadlineMs);
    put32(ctx, fw::kFwCommonCtxReadOffsetNeedsReset, 0);
    put32(ctx, fw::kFwCommonCtxFWMemCtx, aux_fw(fw::kAuxFwMemCtx));
    put32(ctx, fw::kFwCommonCtxServerID, 1);
    put32(ctx, fw::kFwCommonCtxPID, 1);
    put32(ctx, fw::kFwCommonCtxGeomOOMDisabled, 0);
    __builtin_memcpy(ctx + fw::kFwCommonCtxProcName, "pvr-rogue", 9);
    put32(ctx, fw::kFwCommonCtxDeferCount, 0);
    (void)flush_range(ring, ctx, fw::kFwTdmCtxSize);

    // Client CCB control: only the wrap mask is non-zero; the KICK command
    // carries the authoritative write offset.
    uint8_t* const ccb_ctl = aux + fw::kAuxClientCcbCtl;
    __builtin_memset(ccb_ctl, 0, fw::kFwCccbCtlSize);
    put32(ccb_ctl, fw::kFwCccbCtlWrapMask, fw::kAuxClientCcbBytes - 1u);
    (void)flush_range(ring, ccb_ctl, fw::kFwCccbCtlSize);

    // 40-byte client CCB stream: NULL, UPDATE with one UFO.
    uint8_t* const ccb = aux + fw::kAuxClientCcb;
    put32(ccb, 0x00 + fw::kFwCcbHeaderType, fw::kFwCcbCmdNull);
    put32(ccb, 0x00 + fw::kFwCcbHeaderSizeField, 0);
    put32(ccb, 0x00 + fw::kFwCcbHeaderExtJobRef, 0);
    put32(ccb, 0x00 + fw::kFwCcbHeaderIntJobRef, 0);
    put32(ccb, 0x10 + fw::kFwCcbHeaderType, fw::kFwCcbCmdUpdate);
    put32(ccb, 0x10 + fw::kFwCcbHeaderSizeField, 8u);
    put32(ccb, 0x10 + fw::kFwCcbHeaderExtJobRef, 0);
    put32(ccb, 0x10 + fw::kFwCcbHeaderIntJobRef, 0);
    put32(ccb, 0x20 + fw::kFwUfoAddr, aux_fw(fw::kAuxKickUfo));
    put32(ccb, 0x20 + fw::kFwUfoValue, fw::kKickUfoExpected);
    put32(aux, fw::kAuxKickUfo, fw::kKickUfoSentinel);
    (void)flush_range(ring, ccb, 0x40u);
    (void)flush_range(ring, aux + fw::kAuxKickUfo, 4u);
    (void)flush_range(ring, ccb_ctl, fw::kFwCccbCtlSize);
    program_exec_bases(Mmio{g_ram.mmio_va});
    uint8_t cmd[fw::kKccbCmdSize]{};
    put32(cmd, 0, fw::kKccbCmdKick);
    put32(cmd, fw::kKccbKickContextOffset, aux_fw(fw::kAuxFwTdmCtx));
    put32(cmd, fw::kKccbKickCwOffOffset, 40u);
    put32(cmd, fw::kKccbKickCwWrapOffset, fw::kAuxClientCcbBytes - 1u);
    put32(cmd, fw::kKccbKickNumCleanupOffset, 0);
    const KccbResult res = kccb_submit(ring, cmd, sizeof(cmd), 500u);

    uint32_t ccb_read = 0;
    uint32_t ccb_dep = 0;
    uint32_t ufo = 0;
    uint32_t elapsed = 0;
    for (;;) {
        (void)flush_range(ring, ccb_ctl, fw::kFwCccbCtlSize);
        (void)flush_range(ring, aux + fw::kAuxKickUfo, 4u);
        ccb_read = volatile_get32(ccb_ctl, fw::kFwCccbCtlReadOffset);
        ccb_dep = volatile_get32(ccb_ctl, fw::kFwCccbCtlDepOffset);
        ufo = volatile_get32(aux, fw::kAuxKickUfo);
        if (ufo == fw::kKickUfoExpected || elapsed >= 1000u) break;
        usr::sleep_ms(ring, 1u);
        ++elapsed;
    }
    // Final sample after the polling loop, then drain firmware CCB messages.
    (void)flush_range(ring, ccb_ctl, fw::kFwCccbCtlSize);
    (void)flush_range(ring, aux + fw::kAuxKickUfo, 4u);
    ccb_read = volatile_get32(ccb_ctl, fw::kFwCccbCtlReadOffset);
    ccb_dep = volatile_get32(ccb_ctl, fw::kFwCccbCtlDepOffset);
    ufo = volatile_get32(aux, fw::kAuxKickUfo);
    fwccb_drain(ring);

    (void)flush_range(ring, aux + fw::kAuxFwMemCtx, fw::kFwMemCtxSize);
    usr::KlogLine(ring).s("[pvr-rogue] p3 memctx pcset=0x")
        .x(get32(aux, fw::kAuxFwMemCtx + fw::kFwMemCtxPageCatBaseRegSet));
    st.kick_ok = ufo == fw::kKickUfoExpected;
    st.kick_submitted = res.ok;
    st.kick_consumed = res.consumed;
    st.kick_slot = res.slot;
    st.kick_rtn = res.rtn;
    st.kick_ccb_read = ccb_read;
    st.kick_ccb_dep = ccb_dep;
    st.kick_ufo = ufo;
    st.kick_poll_ms = elapsed;
    st.fwccb_drained = g_ram.fwccb_drained;

    usr::KlogLine(ring).s("[pvr-rogue] phase3")
        .s(" ctx=0x").x(aux_fw(fw::kAuxFwTdmCtx))
        .s(" kick=").s(st.kick_ok ? "ok" : "fail")
        .s(" submitted=").u(st.kick_submitted ? 1u : 0u)
        .s(" consumed=").u(st.kick_consumed ? 1u : 0u)
        .s(" slot=").u(st.kick_slot)
        .s(" rtn=0x").x(st.kick_rtn)
        .s(" cco_rd=").u(st.kick_ccb_read)
        .s(" cco_dep=").u(st.kick_ccb_dep)
        .s(" ufo=0x").x(st.kick_ufo)
        .s(" poll_ms=").u(st.kick_poll_ms)
        .s(" fwccb=").u(st.fwccb_drained);
    if (!st.kick_ok) {
        const Mmio mmio{g_ram.mmio_va};
        usr::KlogLine(ring).s("[pvr-rogue] phase3 fail")
            .s(" mips_irq=0x").x(mmio.rd32(fw::kRegMipsIrqStatus))
            .s(" mips_exc=0x").x(mmio.rd32(fw::kRegMipsExceptionStatus))
            .s(" mips_unmapped=0x").x(mmio.rd32(fw::kRegMipsRemapUnmappedStatus));
    }
}

void runtime_phase4(abi::IoRing& ring, BootStatus& st) {
    if (!g_ram.booted || !g_ram.aux.va || !st.mmu_ready) {
        usr::KlogLine(ring).s("[pvr-rogue] phase4: skipped")
            .s(" booted=").u(g_ram.booted ? 1u : 0u)
            .s(" aux=").u(g_ram.aux.va ? 1u : 0u)
            .s(" mmu=").u(st.mmu_ready ? 1u : 0u);
        return;
    }
    uint8_t* const aux = g_ram.aux.va;
    auto aux_fw = [](uint32_t off) -> uint32_t {
        return fw::kMipsHeapBase + fw::kAuxHeapOffset + off;
    };

    DmaBlock pds{}, usc{}, pds_pd{}, pds_pt{}, usc_pd{}, usc_pt{};
    auto log_phase4 = [&]() {
        usr::KlogLine(ring).s("[pvr-rogue] phase4")
            .s(" clear=").s(st.clear_ok ? "ok" : "fail")
            .s(" dest_va=0x").x(static_cast<uint32_t>(fw::kClientGpuVaTest >> 32), 8)
            .x(static_cast<uint32_t>(fw::kClientGpuVaTest), 8)
            .s(" pds=0x").x(static_cast<uint32_t>(pds.pa >> 32), 8)
            .x(static_cast<uint32_t>(pds.pa), 8)
            .s(" usc=0x").x(static_cast<uint32_t>(usc.pa >> 32), 8)
            .x(static_cast<uint32_t>(usc.pa), 8)
            .s(" mmu=").s(st.clear_mmu_ok ? "ok" : "fail")
            .s(" sync=0x").x(st.clear_mmu_sync)
            .s(" submitted=").u(st.clear_submitted ? 1u : 0u)
            .s(" consumed=").u(st.clear_consumed ? 1u : 0u)
            .s(" slot=").u(st.clear_slot)
            .s(" rtn=0x").x(st.clear_rtn)
            .s(" cco_rd=").u(st.clear_ccb_read)
            .s(" cco_dep=").u(st.clear_ccb_dep)
            .s(" ufo=0x").x(st.clear_ufo)
            .s(" word=0x").x(st.clear_word0)
            .s(" mismatch=").u(st.clear_mismatches)
            .s(" poll_ms=").u(st.clear_poll_ms);
        if (!st.clear_ok) {
            const Mmio mmio{g_ram.mmio_va};
            usr::KlogLine(ring).s("[pvr-rogue] phase4 fail")
                .s(" mips_irq=0x").x(mmio.rd32(fw::kRegMipsIrqStatus))
                .s(" mips_exc=0x").x(mmio.rd32(fw::kRegMipsExceptionStatus))
                .s(" mips_unmapped=0x").x(mmio.rd32(fw::kRegMipsRemapUnmappedStatus));
            if (aux) {
                const uint32_t tptr = get32(g_ram.data.va, 0xc003256cu - 0xc0032000u);
                const uint32_t toff = fw::kAuxSysData + 0xdd0u;
                (void)flush_range(ring, aux + toff, 0x40u);
                usr::KlogLine(ring).s("[pvr-rogue] timeoutrec")
                    .s(" ptr=0x").x(tptr)
                    .s(" w=0x").x(get32(aux, toff + 0u))
                    .x(get32(aux, toff + 4u))
                    .x(get32(aux, toff + 8u))
                    .x(get32(aux, toff + 12u))
                    .s(" w2=0x").x(get32(aux, toff + 16u))
                    .x(get32(aux, toff + 20u))
                    .x(get32(aux, toff + 24u))
                    .x(get32(aux, toff + 28u));
            }
            const uint64_t mmu_fault = mmio.rd64(0xE150u);
            const uint64_t mmu_fault_meta = mmio.rd64(0xE158u);
            const uint64_t clk_ctrl = mmio.rd64(0x0000u);
            const uint64_t clk_status = mmio.rd64(0x0008u);
            const uint64_t soft_reset = mmio.rd64(0x0100u);
            const uint64_t clk_ctrl2 = mmio.rd64(0xD200u);
            const uint64_t clk_status2 = mmio.rd64(0xD208u);
            const uint64_t timer = mmio.rd64(0x0160u);
            usr::KlogLine(ring).s("[pvr-rogue] phase4 fault")
                .s(" mmu=0x").x(static_cast<uint32_t>(mmu_fault >> 32)).x(static_cast<uint32_t>(mmu_fault))
                .s(" meta=0x").x(static_cast<uint32_t>(mmu_fault_meta >> 32)).x(static_cast<uint32_t>(mmu_fault_meta))
                .s(" b0mmu=0x").x(mmio.rd32(0x12B0u))
                .s(" b0req=0x").x(static_cast<uint32_t>(mmio.rd64(0x12B8u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x12B8u)))
                .s(" b1mmu=0x").x(mmio.rd32(0x12C0u))
                .s(" b1req=0x").x(static_cast<uint32_t>(mmio.rd64(0x12C8u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x12C8u)));
            usr::KlogLine(ring).s("[pvr-rogue] phase4 regs")
                .s(" clk_ctrl=0x").x(static_cast<uint32_t>(clk_ctrl >> 32)).x(static_cast<uint32_t>(clk_ctrl))
                .s(" clk_st=0x").x(static_cast<uint32_t>(clk_status >> 32)).x(static_cast<uint32_t>(clk_status))
                .s(" clk2_ctrl=0x").x(static_cast<uint32_t>(clk_ctrl2 >> 32)).x(static_cast<uint32_t>(clk_ctrl2))
                .s(" clk2_st=0x").x(static_cast<uint32_t>(clk_status2 >> 32)).x(static_cast<uint32_t>(clk_status2))
                .s(" sreset=0x").x(static_cast<uint32_t>(soft_reset >> 32)).x(static_cast<uint32_t>(soft_reset))
                .s(" timer=0x").x(static_cast<uint32_t>(timer >> 32)).x(static_cast<uint32_t>(timer))
                .s(" event=0x").x(mmio.rd32(0x0130u))
                .s(" isp_ctl=0x").x(mmio.rd32(0x0F38u))
                .s(" isp_st=0x").x(mmio.rd32(0x1038u));
            usr::KlogLine(ring).s("[pvr-rogue] phase4 regs_idle")
                .s(" slc_idle=0x").x(mmio.rd32(0x3898u))
                .s(" mars_idle=0x").x(mmio.rd32(0x08F8u))
                .s(" sidekick=0x").x(mmio.rd32(0x03C8u))
                .s(" mts_int=0x").x(mmio.rd32(0x0B98u))
                .s(" mts_bg=0x").x(mmio.rd32(0x0BA0u))
                .s(" int_assoc=0x").x(mmio.rd32(0x0B40u))
                .s(" bg_assoc=0x").x(mmio.rd32(0x0B30u));
            usr::KlogLine(ring).s("[pvr-rogue] phase4 regs_bif")
                .s(" bif_ctrl=0x").x(mmio.rd32(0x12A8u))
                .s(" bif_entry=0x").x(mmio.rd32(0x1290u))
                .s(" bif_ent_st=0x").x(static_cast<uint32_t>(mmio.rd64(0x1288u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x1288u)))
                .s(" bif_st=0x").x(mmio.rd32(0x12D0u))
                .s(" cat0=0x").x(static_cast<uint32_t>(mmio.rd64(0x1200u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x1200u)))
                .s(" pc_pa=0x").x(static_cast<uint32_t>(g_ram.mmu_pc.pa >> 32)).x(static_cast<uint32_t>(g_ram.mmu_pc.pa));
            (void)flush_range(ring, aux + fw::kAuxFwMemCtx, fw::kFwMemCtxSize);
            (void)flush_range(ring, aux + fw::kAuxFwTdmCtx, fw::kFwTdmCtxSize);
            usr::KlogLine(ring).s("[pvr-rogue] phase4 memctx")
                .s(" pc=0x").x(get32(aux, fw::kAuxFwMemCtx + 4u)).x(get32(aux, fw::kAuxFwMemCtx + 0u))
                .s(" pcset=0x").x(get32(aux, fw::kAuxFwMemCtx + fw::kFwMemCtxPageCatBaseRegSet))
                .s(" bp=0x").x(get32(aux, fw::kAuxFwMemCtx + fw::kFwMemCtxBreakpointAddr))
                .s(" flags=0x").x(get32(aux, fw::kAuxFwMemCtx + fw::kFwMemCtxFlags))
                .s(" ctxflags=0x").x(get32(aux, fw::kAuxFwTdmCtx + fw::kFwCommonCtxFlags))
                .s(" prio=").u(get32(aux, fw::kAuxFwTdmCtx + fw::kFwCommonCtxPriority))
                .s(" seq=").u(get32(aux, fw::kAuxFwTdmCtx + fw::kFwCommonCtxPrioritySeq))
                .s(" misc=0x").x(get32(aux, fw::kAuxFwTdmCtx + fw::kFwCommonCtxMiscFlags))
                .s(" wait=0x").x(get32(aux, fw::kAuxFwTdmCtx + fw::kFwCommonCtxWaitSignalAddr));
            usr::KlogLine(ring).s("[pvr-rogue] phase4 ctxraw")
                .s(" d0=").x(get32(aux, fw::kAuxFwTdmCtx + 0x40u)).x(get32(aux, fw::kAuxFwTdmCtx + 0x44u))
                .s(" d1=").x(get32(aux, fw::kAuxFwTdmCtx + 0x48u)).x(get32(aux, fw::kAuxFwTdmCtx + 0x4Cu))
                .s(" d2=").x(get32(aux, fw::kAuxFwTdmCtx + 0x50u)).x(get32(aux, fw::kAuxFwTdmCtx + 0x54u))
                .s(" d3=").x(get32(aux, fw::kAuxFwTdmCtx + 0x58u)).x(get32(aux, fw::kAuxFwTdmCtx + 0x5Cu))
                .s(" d4=").x(get32(aux, fw::kAuxFwTdmCtx + 0x60u)).x(get32(aux, fw::kAuxFwTdmCtx + 0x64u))
                .s(" d5=").x(get32(aux, fw::kAuxFwTdmCtx + 0x70u)).x(get32(aux, fw::kAuxFwTdmCtx + 0x74u))
                .s(" d6=").x(get32(aux, fw::kAuxFwTdmCtx + 0x80u)).x(get32(aux, fw::kAuxFwTdmCtx + 0x84u));
            if (g_ram.aux.va) {
                uint8_t* const hwr = g_ram.aux.va + fw::kAuxHwrInfoBuf;
                (void)flush_range(ring, hwr, fw::kHwrInfoBufSize);
                usr::KlogLine(ring).s("[pvr-rogue] hwr")
                    .s(" wridx=").u(get32(hwr, 2180u))
                    .s(" cnt=").u(get32(hwr, 2176u));
                for (uint32_t i = 0; i < 16u; ++i) {
                    const uint32_t base = i * 136u;
                    const uint32_t type = get32(hwr, base + 72u);
                    const uint32_t dm = get32(hwr, base + 76u);
                    const uint32_t num = get32(hwr, base + 60u);
                    if (type == 0u && dm == 0u && num == 0u) continue;
                    usr::KlogLine(ring).s("[pvr-rogue] hwr[").u(i).s("]")
                        .s(" num=").u(num)
                        .s(" dm=").u(dm)
                        .s(" type=").u(type)
                        .s(" frame=").u(get32(hwr, base + 48u))
                        .s(" event=0x").x(get32(hwr, base + 64u))
                        .s(" rec=0x").x(get32(hwr, base + 68u))
                        .s(" d0=0x").x(get32(hwr, base + 4u)).x(get32(hwr, base + 0u))
                        .s(" d1=0x").x(get32(hwr, base + 12u)).x(get32(hwr, base + 8u))
                        .s(" d2=0x").x(get32(hwr, base + 20u)).x(get32(hwr, base + 16u));
                }
            }
        }
    };

    if (!alloc_dma(ring, pds, 1u, 0x7121) ||
        !alloc_dma(ring, usc, 1u, 0x7122) ||
        !alloc_dma(ring, pds_pd, 1u, 0x7123) ||
        !alloc_dma(ring, pds_pt, 1u, 0x7124) ||
        !alloc_dma(ring, usc_pd, 1u, 0x7125) ||
        !alloc_dma(ring, usc_pt, 1u, 0x7126)) {
        usr::KlogLine(ring).s("[pvr-rogue] phase4: DMA allocation failed");
        log_phase4();
        return;
    }
    const uint32_t page_mask = fw::kBlockSize - 1u;
    const bool aligned = (pds.pa & page_mask) == 0 &&
                         (usc.pa & page_mask) == 0 &&
                         (pds_pd.pa & page_mask) == 0 &&
                         (pds_pt.pa & page_mask) == 0 &&
                         (usc_pd.pa & page_mask) == 0 &&
                         (usc_pt.pa & page_mask) == 0;
    const bool in_range = (pds.pa >> 40) == 0 && (usc.pa >> 40) == 0 &&
                          (pds_pd.pa >> 40) == 0 && (pds_pt.pa >> 40) == 0 &&
                          (usc_pd.pa >> 40) == 0 && (usc_pt.pa >> 40) == 0;
    if (!aligned || !in_range) {
        usr::KlogLine(ring).s("[pvr-rogue] phase4: invalid DMA address/alignment");
        log_phase4();
        return;
    }
    __builtin_memset(pds.va, 0, pds.bytes);
    __builtin_memset(usc.va, 0, usc.bytes);
    __builtin_memset(pds_pd.va, 0, pds_pd.bytes);
    __builtin_memset(pds_pt.va, 0, pds_pt.bytes);
    __builtin_memset(usc_pd.va, 0, usc_pd.bytes);
    __builtin_memset(usc_pt.va, 0, usc_pt.bytes);

    const uint64_t dest_va = fw::kClientGpuVaTest;
    uint32_t pds_words[fw::kTq3dClearPdsWordCount]{};
    fw::tq3d_clear_pds_words(dest_va, pds_words);
    for (uint32_t i = 0; i < fw::kTq3dClearPdsWordCount; ++i) {
        put32(pds.va, i * 4u, pds_words[i]);
    }
    for (uint32_t i = 0; i < 2u; ++i) {
        put32(usc.va, i * 4u, fw::kTq3dClearEotNop[i]);
    }
    for (uint32_t i = 0; i < fw::kTq3dClearEotCodeWords; ++i) {
        put32(usc.va, fw::kTq3dClearEotOffset + i * 4u, fw::kTq3dClearEotCode[i]);
    }
    for (uint32_t off = 0; off < fw::kBlockSize; off += 4u) {
        put32(g_ram.test_buf.va, off, 0x50565232u ^ off);
    }

    uint8_t* const pc = g_ram.mmu_pc.va;
    const uint32_t existing_pci = mmu::pc_index(fw::kClientGpuVaTest);
    const uint32_t pds_pci = mmu::pc_index(fw::kPdsPageVa);
    const uint32_t usc_pci = mmu::pc_index(fw::kUscEotVa);
    if (pds_pci == existing_pci || usc_pci == existing_pci ||
        pds_pci == usc_pci ||
        get32(pc, existing_pci * 4u) == 0u ||
        get32(pc, pds_pci * 4u) != 0u ||
        get32(pc, usc_pci * 4u) != 0u) {
        usr::KlogLine(ring).s("[pvr-rogue] phase4: PC entry collision");
        log_phase4();
        return;
    }
    put64(pds_pt.va, mmu::pt_index(fw::kPdsPageVa) * 8u,
          mmu::pte_entry(pds.pa, 0));
    put64(pds_pd.va, mmu::pd_index(fw::kPdsPageVa) * 8u,
          mmu::pd_entry(pds_pt.pa));
    put32(pc, pds_pci * 4u, mmu::pc_entry(pds_pd.pa));
    put64(usc_pt.va, mmu::pt_index(fw::kUscEotVa) * 8u,
          mmu::pte_entry(usc.pa, 0));
    put64(usc_pd.va, mmu::pd_index(fw::kUscEotVa) * 8u,
          mmu::pd_entry(usc_pt.pa));
    put32(pc, usc_pci * 4u, mmu::pc_entry(usc_pd.pa));

    g_ram.pds_buf = pds;
    g_ram.usc_eot = usc;
    g_ram.mmu_pds_pd = pds_pd;
    g_ram.mmu_pds_pt = pds_pt;
    g_ram.mmu_usc_pd = usc_pd;
    g_ram.mmu_usc_pt = usc_pt;

    (void)flush_range(ring, pds_pt.va, pds_pt.bytes);
    (void)flush_range(ring, usc_pt.va, usc_pt.bytes);
    (void)flush_range(ring, pds_pd.va, pds_pd.bytes);
    (void)flush_range(ring, usc_pd.va, usc_pd.bytes);
    (void)flush_range(ring, g_ram.mmu_pc.va, g_ram.mmu_pc.bytes);
    (void)flush_range(ring, pds.va, pds.bytes);
    (void)flush_range(ring, usc.va, usc.bytes);
    (void)flush_range(ring, g_ram.test_buf.va, g_ram.test_buf.bytes);

    uint8_t* const sync_ptr = aux + fw::kAuxMmuCacheSync;
    (void)flush_range(ring, sync_ptr, 4u);
    const uint32_t cur_sync = volatile_get32(aux, fw::kAuxMmuCacheSync);
    const uint32_t next_sync = cur_sync + 1u;
    uint8_t cache_cmd[fw::kKccbCmdSize]{};
    put32(cache_cmd, 0, fw::kKccbCmdMmucache);
    put32(cache_cmd, fw::kKccbMmucacheFlagsOffset, fw::kKccbMmucacheFlagsAll);
    put32(cache_cmd, fw::kKccbMmucacheSyncOffset, aux_fw(fw::kAuxMmuCacheSync));
    put32(cache_cmd, fw::kKccbMmucacheUpdateOffset, next_sync);
    (void)kccb_submit(ring, cache_cmd, sizeof(cache_cmd), 500u);

    uint32_t sync = 0;
    uint32_t mmu_elapsed = 0;
    for (;;) {
        (void)flush_range(ring, sync_ptr, 4u);
        sync = volatile_get32(aux, fw::kAuxMmuCacheSync);
        if (sync == next_sync || mmu_elapsed >= 500u) break;
        usr::sleep_ms(ring, 1u);
        ++mmu_elapsed;
    }
    st.clear_mmu_ok = sync == next_sync;
    st.clear_mmu_sync = sync;
    if (!st.clear_mmu_ok) {
        log_phase4();
        return;
    }
    uint8_t* const ccb = aux + fw::kAuxClientCcb;
    uint8_t* const ccb_ctl = aux + fw::kAuxClientCcbCtl;
    __builtin_memset(ccb + 0x28u, 0, 0xF0u - 0x28u);

    const uint32_t tq_off = 0x28u;
    put32(ccb, tq_off + fw::kFwCcbHeaderType, fw::kFwCcbCmdTq3D);
    put32(ccb, tq_off + fw::kFwCcbHeaderSizeField, 160u);
    put32(ccb, tq_off + fw::kFwCcbHeaderExtJobRef, 0u);
    put32(ccb, tq_off + fw::kFwCcbHeaderIntJobRef, 0u);
    put32(ccb, 0x38u, 0u); // frame
    put32(ccb, 0x3Cu, 0u); // pad

    const uint32_t regs = 0x40u;
    put32(ccb, regs + 0x00u, 0u); // BGOBJVALS
    put32(ccb, regs + 0x04u, 0x00001ff8u); // USC_PIXEL_OUTPUT_CTRL
    put32(ccb, regs + 0x08u, 0xff4080ffu); // CLEAR_REGISTER0
    put32(ccb, regs + 0x0Cu, 0u); // CLEAR_REGISTER1
    put32(ccb, regs + 0x10u, 0u); // CLEAR_REGISTER2
    put32(ccb, regs + 0x14u, 0u); // CLEAR_REGISTER3
    put32(ccb, regs + 0x18u, 0x00010001u); // ISP_MTILE_SIZE
    put32(ccb, regs + 0x1Cu, 0u); // ISP_RENDER_ORIGIN
    put32(ccb, regs + 0x20u, 0x00023000u); // ISP_CTL
    put32(ccb, regs + 0x24u, 0u); // ISP_AA
    put32(ccb, regs + 0x28u, 0x00000202u); // EVENT_PIXEL_PDS_INFO
    put32(ccb, regs + 0x2Cu, 0x00010020u); // EVENT_PIXEL_PDS_CODE
    put32(ccb, regs + 0x30u, 0x00010000u); // EVENT_PIXEL_PDS_DATA
    put32(ccb, regs + 0x34u, 0x00000003u); // ISP_RENDER
    put32(ccb, regs + 0x38u, 0u); // ISP_RGN
    put32(ccb, regs + 0x3Cu, 0x000f000fu); // FRAG_SCREEN
    put64(ccb, regs + 0x40u, 0ull); // PDS_BGND0_BASE
    put64(ccb, regs + 0x48u, 0ull); // PDS_BGND1_BASE
    put64(ccb, regs + 0x50u, 0ull); // PDS_BGND3_SIZEINFO
    put64(ccb, regs + 0x58u, 0ull); // ISP_MTILE_BASE
    put64(ccb, regs + 0x60u, 0x0200001c68800000ull); // PBE_WORDX_MRTY[0]
    put64(ccb, regs + 0x68u, 0x0000000f0000000full); // PBE_WORDX_MRTY[1]
    // regs + 0x70..0x8f remain zero.
    put32(ccb, 0x38u + 0x98u, 0u); // ui32Flags
    put32(ccb, 0x38u + 0x9Cu, 0u); // pad

    const uint32_t upd_off = 0xD8u;
    put32(ccb, upd_off + fw::kFwCcbHeaderType, fw::kFwCcbCmdUpdate);
    put32(ccb, upd_off + fw::kFwCcbHeaderSizeField, 8u);
    put32(ccb, upd_off + fw::kFwCcbHeaderExtJobRef, 0u);
    put32(ccb, upd_off + fw::kFwCcbHeaderIntJobRef, 0u);
    put32(ccb, 0xE8u + fw::kFwUfoAddr, aux_fw(fw::kAuxClearUfo));
    put32(ccb, 0xE8u + fw::kFwUfoValue, fw::kClearUfoExpected);
    put32(aux, fw::kAuxClearUfo, fw::kClearUfoSentinel);
    (void)flush_range(ring, ccb + 0x28u, 0xF0u - 0x28u);
    (void)flush_range(ring, ccb_ctl, fw::kFwCccbCtlSize);
    (void)flush_range(ring, aux + fw::kAuxClearUfo, 4u);

    program_exec_bases(Mmio{g_ram.mmio_va});
    uint8_t cmd[fw::kKccbCmdSize]{};
    put32(cmd, 0, fw::kKccbCmdKick);
    put32(cmd, fw::kKccbKickContextOffset, aux_fw(fw::kAuxFwTdmCtx));
    put32(cmd, fw::kKccbKickCwOffOffset, 0xF0u);
    put32(cmd, fw::kKccbKickCwWrapOffset, fw::kAuxClientCcbBytes - 1u);
    put32(cmd, fw::kKccbKickNumCleanupOffset, 0u);
    const KccbResult res = kccb_submit(ring, cmd, sizeof(cmd), 500u);
    usr::KlogLine(ring).s("[pvr-rogue] phase4 kick p4v=1")
        .s(" cfg=0x").x(static_cast<uint32_t>(reinterpret_cast<uintptr_t>(g_ram.config.va)))
        .s(" ok=").u(res.ok ? 1u : 0u)
        .s(" consumed=").u(res.consumed ? 1u : 0u)
        .s(" slot=").u(res.slot)
        .s(" rtn=0x").x(res.rtn)
        .s(" ms=").u(res.poll_ms)
        .s(" irq=").u(res.irq_fired ? 1u : 0u);

    uint32_t ccb_read = 0;
    uint32_t ccb_dep = 0;
    uint32_t ufo = 0;
    uint32_t elapsed = 0;
    uint32_t prev_key[20];
    for (uint32_t i = 0; i < 20u; ++i) prev_key[i] = 0xFFFFFFFFu;
    for (;;) {
        (void)flush_range(ring, ccb_ctl, fw::kFwCccbCtlSize);
        (void)flush_range(ring, aux + fw::kAuxClearUfo, 4u);
        ccb_read = volatile_get32(ccb_ctl, fw::kFwCccbCtlReadOffset);
        ccb_dep = volatile_get32(ccb_ctl, fw::kFwCccbCtlDepOffset);
        ufo = volatile_get32(aux, fw::kAuxClearUfo);
        if (ufo == fw::kClearUfoExpected || elapsed >= 2000u) break;
        {
            uint32_t* const fwd = reinterpret_cast<uint32_t*>(g_ram.data.va);
            auto fw32f = [&](uint32_t va) -> uint32_t {
                return get32(g_ram.data.va, va - 0xc0032000u);
            };
            if (elapsed == 0u) (void)fwd;
            (void)flush_range(ring, g_ram.data.va + 0x400u, 0x2000u);
            const Mmio mmio{g_ram.mmio_va};
            const uint32_t key[20] = {
                fw32f(0xc0032e28u), fw32f(0xc0032e9cu), fw32f(0xc00324c0u),
                fw32f(0xc0033340u), fw32f(0xc0032848u), fw32f(0xc0032850u),
                fw32f(0xc0032858u), fw32f(0xc003285cu),
                mmio.rd32(0x1208u), mmio.rd32(0x120cu), mmio.rd32(0x1240u),
                mmio.rd32(0x0f08u), fw32f(0xc0032564u), fw32f(0xc0032e48u),
                mmio.rd32(0x12b0u), mmio.rd32(0x12c0u), mmio.rd32(0x0130u),
                mmio.rd32(0x03c8u), mmio.rd32(0x3898u), mmio.rd32(0x0890u),
            };
            bool changed = false;
            for (uint32_t i = 0; i < 20u; ++i) if (key[i] != prev_key[i]) changed = true;
            if (changed) {
                for (uint32_t i = 0; i < 20u; ++i) prev_key[i] = key[i];
                (void)flush_range(ring, aux + fw::kAuxFwMemCtx, fw::kFwMemCtxSize);
                const uint32_t ctxlo = get32(aux, fw::kAuxFwMemCtx + 0u);
                const uint32_t ctxhi = get32(aux, fw::kAuxFwMemCtx + 4u);
                const uint32_t pcset = get32(aux, fw::kAuxFwMemCtx + fw::kFwMemCtxPageCatBaseRegSet);
                const uint32_t bpctl = get32(aux, fw::kAuxFwMemCtx + fw::kFwMemCtxBreakpointCtl);
                const uint32_t flg = get32(aux, fw::kAuxFwMemCtx + fw::kFwMemCtxFlags);
                const uint32_t tptr = fw32f(0xc003256cu);
                uint32_t tr = 0, tm = 0, tc = 0;
                uint32_t tw0 = 0, tw1 = 0, tw2 = 0, tw3 = 0;
                if (tptr >= 0xc0100000u && tptr + 0xe00u < 0xc0100000u + fw::kAuxBlockBytes) {
                    const uint32_t toff = fw::kAuxSysData + 0xdd0u;
                    (void)flush_range(ring, aux + toff, 0x40u);
                    tw0 = get32(aux, toff + 0u);
                    tr = get32(aux, toff + 4u);
                    tm = get32(aux, toff + 8u);
                    tc = get32(aux, toff + 12u);
                    tw1 = get32(aux, toff + 16u);
                    tw2 = get32(aux, toff + 20u);
                    tw3 = get32(aux, toff + 24u);
                }
                usr::KlogLine(ring).s("[pvr-rogue] ms ").u(elapsed)
                    .s(" e28=0x").x(key[0]).s(" e9c=0x").x(key[1]).s(" 24c0=0x").x(key[2])
                    .s(" d38=0x").x(key[5]).s(" d3c=0x").x(key[6]).s(" d40=0x").x(key[7])
                    .s(" bif1=0x").x(key[8]).x(key[9]);
                usr::KlogLine(ring).s("[pvr-rogue] ms2 ").u(elapsed)
                    .s(" catidx=0x").x(key[10]).s(" isp=0x").x(key[11])
                    .s(" pcset=0x").x(pcset).s(" bp=0x").x(bpctl).s(" flg=0x").x(flg)
                    .s(" ctx=0x").x(ctxhi).x(ctxlo);
                usr::KlogLine(ring).s("[pvr-rogue] ms3 ").u(elapsed)
                    .s(" tptr=0x").x(tptr)
                    .s(" treg=0x").x(tr).s(" tmask=0x").x(tm).s(" tcnt=0x").x(tc)
                    .s(" tw=0x").x(tw0).x(tw1).x(tw2).x(tw3);
                const uint32_t powst = get32(aux, fw::kAuxSysData + fw::kSysDataPowState);
                const uint32_t hwrfl = get32(aux, fw::kAuxSysData + fw::kSysDataHwrStateFlags);
                usr::KlogLine(ring).s("[pvr-rogue] ms4 ").u(elapsed)
                    .s(" hwr=0x").x(key[12]).s(" cfg=0x").x(key[13])
                    .s(" b0=0x").x(key[14]).s(" b1=0x").x(key[15])
                    .s(" ev=0x").x(key[16]).s(" sk=0x").x(key[17])
                    .s(" slcidle=0x").x(key[18]).s(" xpu=0x").x(key[19])
                    .s(" pow=0x").x(powst).s(" hwrs=0x").x(hwrfl)
                    .s(" rec=0x").x(get32(aux, fw::kAuxSysData + fw::kSysDataHwrStateFlags + 4u))
                    .s(" cat0=0x").x(mmio.rd32(0x1200u))
                    .s(" catidx=0x").x(mmio.rd32(0x1240u));
            }
        }
        if (elapsed == 5u && g_ram.config.va) {
            uint8_t* const sysinit = g_ram.config.va + fw::kConfigSysInitOffset;
            (void)flush_range(ring, sysinit, fw::kMipsStateSize);
            usr::KlogLine(ring).s("[pvr-rogue] mips_state")
                .s(" errst=0x").x(get32(sysinit, 0u))
                .s(" sync=0x").x(get32(sysinit, 4u))
                .s(" errpc=0x").x(get32(sysinit, 8u))
                .s(" status=0x").x(get32(sysinit, 12u))
                .s(" cause=0x").x(get32(sysinit, 16u))
                .s(" epc=0x").x(get32(sysinit, 24u))
                .s(" unmapped=0x").x(get32(sysinit, 44u));
            for (uint32_t i = 0; i < 16u; ++i) {
                const uint32_t base = 48u + i * 16u;
                const uint32_t pm = get32(sysinit, base);
                const uint32_t hi = get32(sysinit, base + 4u);
                const uint32_t lo0 = get32(sysinit, base + 8u);
                const uint32_t lo1 = get32(sysinit, base + 12u);
                if (pm == 0u && hi == 0u && lo0 == 0u && lo1 == 0u) continue;
                usr::KlogLine(ring).s("[pvr-rogue] tlb ").u(i)
                    .s(" pm=0x").x(pm).s(" hi=0x").x(hi)
                    .s(" lo0=0x").x(lo0).s(" lo1=0x").x(lo1);
            }
            for (uint32_t i = 0; i < 32u; ++i) {
                const uint32_t base = 304u + i * 8u;
                const uint32_t lo = get32(sysinit, base);
                const uint32_t hi = get32(sysinit, base + 4u);
                if (lo == 0u && hi == 0u) continue;
                usr::KlogLine(ring).s("[pvr-rogue] rmap ").u(i)
                    .s(" lo=0x").x(lo).s(" hi=0x").x(hi);
            }
        }
        if (elapsed == 60u && g_ram.config.va) {
            uint8_t* const si = g_ram.config.va + fw::kConfigSysInitOffset;
            put32(si, fw::kMipsStateSync, 0u);
            (void)flush_range(ring, si, fw::kMipsStateSize);
            const Mmio mmio{g_ram.mmio_va};
            mmio.wr64(0x08B8u, 1u);
            (void)mmio.rd32(0x08B8u);
            uint32_t exc = mmio.rd32(0x08D0u);
            usr::KlogLine(ring).s("[pvr-rogue] nmi pre exc=0x").x(exc);
            if ((exc & 0x11u) == 0u) {
                mmio.wr64(0x08C0u, 1u);
                (void)mmio.rd32(0x08C0u);
                uint32_t t = 0;
                for (;;) {
                    exc = mmio.rd32(0x08D0u);
                    if ((exc & 0x10u) != 0u || t >= 50u) break;
                    usr::sleep_ms(ring, 1u);
                    ++t;
                }
                usr::KlogLine(ring).s("[pvr-rogue] nmi taken=")
                    .u((exc & 0x10u) ? 1u : 0u).s(" ms=").u(t).s(" exc=0x").x(exc);
                if ((exc & 0x10u) != 0u) {
                    put32(si, fw::kMipsStateSync, 1u);
                    (void)flush_range(ring, si, fw::kMipsStateSize);
                    t = 0;
                    for (;;) {
                        exc = mmio.rd32(0x08D0u);
                        if ((exc & 0x01u) == 0u || t >= 50u) break;
                        usr::sleep_ms(ring, 1u);
                        ++t;
                    }
                    (void)flush_range(ring, si, fw::kMipsStateSize);
                    usr::KlogLine(ring).s("[pvr-rogue] nmi state")
                        .s(" errst=0x").x(get32(si, 0u))
                        .s(" sync=0x").x(get32(si, 4u))
                        .s(" errpc=0x").x(get32(si, 8u))
                        .s(" status=0x").x(get32(si, 12u))
                        .s(" cause=0x").x(get32(si, 16u))
                        .s(" bad=0x").x(get32(si, 20u))
                        .s(" epc=0x").x(get32(si, 24u))
                        .s(" sp=0x").x(get32(si, 28u))
                        .s(" debug=0x").x(get32(si, 32u))
                        .s(" depc=0x").x(get32(si, 36u))
                        .s(" badi=0x").x(get32(si, 40u))
                        .s(" unm=0x").x(get32(si, 44u));
                    {
                        const uint32_t sp = get32(si, 28u);
                        const uint32_t sp_off = (sp >= 0xcf600000u && sp < 0xcf700000u)
                                                    ? (sp - 0xcf600000u) : 0xFFFFFFFFu;
                        if (sp_off != 0xFFFFFFFFu && g_ram.stack_off + sp_off >= 0x40u &&
                            g_ram.stack_off + sp_off + 0x40u <= g_ram.data.bytes) {
                            uint8_t* const sb = g_ram.data.va + g_ram.stack_off + sp_off - 0x40u;
                            (void)flush_range(ring, sb, 0x80u);
                            for (uint32_t w = 0; w < 32u; w += 4u) {
                                usr::KlogLine(ring).s("[pvr-rogue] stk ").u(w * 4u - 0x40u)
                                    .s(" 0x").x(get32(sb, w * 4u))
                                    .s(" 0x").x(get32(sb, w * 4u + 4u))
                                    .s(" 0x").x(get32(sb, w * 4u + 8u))
                                    .s(" 0x").x(get32(sb, w * 4u + 12u));
                            }
                        }
                    }
                    for (uint32_t i = 0; i < 16u; ++i) {
                        const uint32_t base = 48u + i * 16u;
                        const uint32_t pm = get32(si, base);
                        const uint32_t hi = get32(si, base + 4u);
                        const uint32_t lo0 = get32(si, base + 8u);
                        const uint32_t lo1 = get32(si, base + 12u);
                        if (pm == 0u && hi == 0u && lo0 == 0u && lo1 == 0u) continue;
                        usr::KlogLine(ring).s("[pvr-rogue] tlb ").u(i)
                            .s(" pm=0x").x(pm).s(" hi=0x").x(hi)
                            .s(" lo0=0x").x(lo0).s(" lo1=0x").x(lo1);
                    }
                    for (uint32_t i = 0; i < 32u; ++i) {
                        const uint32_t base = 304u + i * 8u;
                        const uint32_t lo = get32(si, base);
                        const uint32_t hi = get32(si, base + 4u);
                        if (lo == 0u && hi == 0u) continue;
                        usr::KlogLine(ring).s("[pvr-rogue] rmap ").u(i)
                            .s(" lo=0x").x(lo).s(" hi=0x").x(hi);
                    }
                }
            }
            mmio.wr64(0x08B8u, 0u);
            (void)mmio.rd32(0x08B8u);
        }
        if (elapsed == 5u || elapsed == 40u || elapsed == 90u ||
            elapsed == 95u || elapsed == 100u || elapsed == 105u ||
            elapsed == 110u || elapsed == 115u || elapsed == 120u) {
            const Mmio mmio{g_ram.mmio_va};
            usr::KlogLine(ring).s("[pvr-rogue] phase4 sample ").u(elapsed)
                .s(" mts_sched=0x").x(mmio.rd32(0x0B00u))
                .s(" mts_en=0x").x(mmio.rd32(0x0BC8u))
                .s(" intctx=0x").x(mmio.rd32(0x0B98u))
                .s(" bgctx=0x").x(mmio.rd32(0x0BA0u))
                .s(" catidx=0x").x(static_cast<uint32_t>(mmio.rd64(0x1240u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x1240u)));
            if (elapsed == 5u) {
                const uint32_t scr0 = mmio.rd32(0x1A00u);
                mmio.wr32(0x1A00u, 0x12345678u);
                const uint32_t scr1 = mmio.rd32(0x1A00u);
                const uint32_t slc2 = mmio.rd32(0x3800u);
                usr::KlogLine(ring).s("[pvr-rogue] phase4 probe")
                    .s(" scr_b=0x").x(scr0)
                    .s(" scr_a=0x").x(scr1)
                    .s(" slc=0x").x(slc2)
                    .s(" sec=0x").x(mmio.rd32(0xA100u))
                    .s(" coreid=0x").x(mmio.rd32(0x0018u))
                    .s(" rev=0x").x(mmio.rd32(0x0020u));
                for (uint32_t ri = 0; ri < 16u; ++ri) {
                    mmio.wr32(0x0880u, (ri << 1) | 1u);
                    (void)mmio.rd32(0x0880u);
                    const uint32_t lo = mmio.rd32(0x0888u);
                    const uint32_t hi = mmio.rd32(0x088Cu);
                    if (lo != 0 || hi != 0) {
                        usr::KlogLine(ring).s("[pvr-rogue] remap ").u(ri)
                            .s(" lo=0x").x(lo).s(" hi=0x").x(hi);
                    }
                }
                const uint32_t probe_ctl = mmio.rd32(0x0F38u);
                mmio.wr32(0x0F38u, 0x00023000u);
                const uint32_t probe_ctl2 = mmio.rd32(0x0F38u);
                mmio.wr32(0x0F38u, probe_ctl);
                usr::KlogLine(ring).s("[pvr-rogue] phase4 ispctl")
                    .s(" b=0x").x(probe_ctl).s(" a=0x").x(probe_ctl2)
                    .s(" ev_en=0x").x(mmio.rd32(0x0128u))
                    .s(" ev_st=0x").x(mmio.rd32(0x0130u))
                    .s(" ev_clr=0x").x(mmio.rd32(0x0138u))
                    .s(" mc0=0x").x(mmio.rd32(0xF308u)).x(mmio.rd32(0xF310u)).x(mmio.rd32(0xF320u)).x(mmio.rd32(0xF328u))
                    .s(" mc1=0x").x(mmio.rd32(0xF330u)).x(mmio.rd32(0xF338u)).x(mmio.rd32(0xF340u)).x(mmio.rd32(0x0890u))
                    .s(" remap=0x").x(mmio.rd64(0x0868u));
                const uint32_t clk0_b = mmio.rd32(0x0000u);
                const uint32_t clk4_b = mmio.rd32(0x0004u);
                mmio.wr32(0x0000u, 0x15155555u);
                mmio.wr32(0x0004u, 0x55555500u);
                const uint32_t clk0_a = mmio.rd32(0x0000u);
                const uint32_t clk4_a = mmio.rd32(0x0004u);
                usr::KlogLine(ring).s("[pvr-rogue] phase4 initprobe")
                    .s(" clk_rb=0x").x(clk0_b).x(clk4_b)
                    .s(" clk_w=0x").x(clk0_a).x(clk4_a)
                    .s(" r720=0x").x(mmio.rd32(0x720u))
                    .s(" r640=0x").x(mmio.rd32(0x640u))
                    .s(" r698=0x").x(mmio.rd32(0x698u))
                    .s(" r658=0x").x(mmio.rd32(0x658u))
                    .s(" r6c0=0x").x(mmio.rd32(0x6C0u))
                    .s(" r608=0x").x(mmio.rd32(0x608u))
                    .s(" r4068=0x").x(mmio.rd32(0x4068u))
                    .s(" r4010=0x").x(mmio.rd32(0x4010u))
                    .s(" r4028=0x").x(mmio.rd32(0x4028u))
                    .s(" r17b8=0x").x(mmio.rd32(0x17B8u))
                    .s(" r1850=0x").x(mmio.rd32(0x1850u))
                    .s(" r1858=0x").x(mmio.rd32(0x1858u))
                    .s(" r1340=0x").x(mmio.rd32(0x1340u))
                    .s(" r1348=0x").x(mmio.rd32(0x1348u))
                    .s(" r1608=0x").x(mmio.rd32(0x1608u))
                    .s(" r478=0x").x(mmio.rd32(0x478u))
                    .s(" r480=0x").x(mmio.rd32(0x480u))
                    .s(" r484=0x").x(mmio.rd32(0x484u))
                    .s(" r12b0=0x").x(mmio.rd32(0x12B0u))
                    .s(" r12c0=0x").x(mmio.rd32(0x12C0u))
                    .s(" r3c8=0x").x(mmio.rd32(0x3C8u))
                    .s(" r3898=0x").x(mmio.rd32(0x3898u))
                    .s(" r3970=0x").x(mmio.rd32(0x3970u))
                    .s(" r1b8=0x").x(mmio.rd32(0x1B8u));
            }
            usr::KlogLine(ring).s("[pvr-rogue] phase4 sample ").u(elapsed)
                .s(" cat0=0x").x(static_cast<uint32_t>(mmio.rd64(0x1200u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x1200u)))
                .s(" cat1=0x").x(static_cast<uint32_t>(mmio.rd64(0x1208u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x1208u)))
                .s(" cat2=0x").x(static_cast<uint32_t>(mmio.rd64(0x1210u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x1210u)));
            usr::KlogLine(ring).s("[pvr-rogue] phase4 sample ").u(elapsed)
                .s(" cat3=0x").x(static_cast<uint32_t>(mmio.rd64(0x1218u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x1218u)))
                .s(" cat4=0x").x(static_cast<uint32_t>(mmio.rd64(0x1220u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x1220u)))
                .s(" cat5=0x").x(static_cast<uint32_t>(mmio.rd64(0x1228u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x1228u)))
                .s(" cat6=0x").x(static_cast<uint32_t>(mmio.rd64(0x1230u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x1230u)));
            {
                uint8_t* const fwd = g_ram.data.va;
                auto fw32 = [&](uint32_t va) -> uint32_t {
                    return get32(fwd, va - 0xc0032000u);
                };
                (void)flush_range(ring, fwd + 0x800u, 0x800u);
                usr::KlogLine(ring).s("[pvr-rogue] fwdata ").u(elapsed)
                    .s(" pend=0x").x(fw32(0xc0032ec0u))
                    .s(" d2=0x").x(fw32(0xc00327b8u)).x(fw32(0xc00327bcu))
                    .s(" d3=0x").x(fw32(0xc0032848u)).x(fw32(0xc003284cu))
                    .s(" d4=0x").x(fw32(0xc00328d8u)).x(fw32(0xc00328dcu))
                    .s(" map=0x").x(fw32(0xc0032eecu)).x(fw32(0xc0032ef0u)).x(fw32(0xc0032ef4u)).x(fw32(0xc0032ef8u))
                    .s(" map2=0x").x(fw32(0xc0032efcu)).x(fw32(0xc0032f00u)).x(fw32(0xc0032f04u));
                usr::KlogLine(ring).s("[pvr-rogue] fwdata2 ").u(elapsed)
                    .s(" e0=0x").x(fw32(0xc0032590u)).x(fw32(0xc0032598u)).x(fw32(0xc00325a0u)).x(fw32(0xc00325a8u))
                    .s(" e1=0x").x(fw32(0xc00325b0u)).x(fw32(0xc00325b8u)).x(fw32(0xc00325c0u)).x(fw32(0xc00325c8u))
                    .s(" g=0x").x(fw32(0xc0032c0cu)).x(fw32(0xc0032c18u)).x(fw32(0xc0032c1cu)).x(fw32(0xc0032c00u));
                usr::KlogLine(ring).s("[pvr-rogue] fwdata4 ").u(elapsed)
                    .s(" x=0x").x(fw32(0xc0032e28u)).x(fw32(0xc0032e9cu)).x(fw32(0xc0032e34u)).x(fw32(0xc0032e24u))
                    .s(" y=0x").x(fw32(0xc0032708u)).x(fw32(0xc0032750u)).x(fw32(0xc003269cu)).x(fw32(0xc00326e4u))
                    .s(" z=0x").x(fw32(0xc0032c68u)).x(fw32(0xc0032540u)).x(fw32(0xc0032544u)).x(fw32(0xc0032548u))
                    .s(" w=0x").x(fw32(0xc00324c0u)).x(fw32(0xc0032f48u)).x(fw32(0xc0032e0cu)).x(fw32(0xc0032e10u))
                    .s(" v=0x").x(fw32(0xc0033340u)).x(fw32(0xc0033344u)).x(fw32(0xc0033348u)).x(fw32(0xc003334cu));
                usr::KlogLine(ring).s("[pvr-rogue] fwdata3 ").u(elapsed)
                    .s(" p0=0x").x(fw32(0xc0032848u)).x(fw32(0xc003284cu)).x(fw32(0xc0032850u)).x(fw32(0xc0032854u))
                    .s(" p1=0x").x(fw32(0xc0032858u)).x(fw32(0xc003285cu)).x(fw32(0xc0032860u)).x(fw32(0xc0032864u))
                    .s(" p2=0x").x(fw32(0xc0032868u)).x(fw32(0xc003286cu)).x(fw32(0xc0032870u)).x(fw32(0xc0032874u))
                    .s(" p3=0x").x(fw32(0xc0032878u)).x(fw32(0xc003287cu)).x(fw32(0xc0032880u)).x(fw32(0xc0032884u));
                usr::KlogLine(ring).s("[pvr-rogue] fwdata3b ").u(elapsed)
                    .s(" q0=0x").x(fw32(0xc0032888u)).x(fw32(0xc003288cu)).x(fw32(0xc0032890u)).x(fw32(0xc0032894u))
                    .s(" q1=0x").x(fw32(0xc00328a4u)).x(fw32(0xc00328a8u)).x(fw32(0xc00328acu))
                    .s(" s0=0x").x(fw32(0xc00325f0u)).x(fw32(0xc0032544u)).x(fw32(0xc0032c00u));
            }
            usr::KlogLine(ring).s("[pvr-rogue] phase4 sample ").u(elapsed)
                .s(" rd=").u(volatile_get32(aux + fw::kAuxClientCcbCtl, fw::kFwCccbCtlReadOffset))
                .s(" dep=").u(volatile_get32(aux + fw::kAuxClientCcbCtl, fw::kFwCccbCtlDepOffset))
                .s(" ufo=0x").x(volatile_get32(aux, fw::kAuxClearUfo))
                .s(" event=0x").x(mmio.rd32(0x0130u))
                .s(" isp_ctl=0x").x(mmio.rd32(0x0F38u))
                .s(" isp_st=0x").x(mmio.rd32(0x1038u))
                .s(" isp_rnd=0x").x(mmio.rd32(0x0F08u))
                .s(" r0=0x").x(mmio.rd32(0x0F00u))
                .s(" r10=0x").x(mmio.rd32(0x0F10u))
                .s(" r18=0x").x(mmio.rd32(0x0F18u))
                .s(" r30=0x").x(mmio.rd32(0x0F30u))
                .s(" r48=0x").x(mmio.rd32(0x0F48u))
                .s(" r88=0x").x(mmio.rd32(0x0F88u))
                .s(" r06a0=0x").x(mmio.rd32(0x06A0u))
                .s(" r4070=0x").x(mmio.rd32(0x4070u))
                .s(" r1510=0x").x(mmio.rd32(0x1510u))
                .s(" ev_en=0x").x(mmio.rd32(0x0128u))
                .s(" ev_clr=0x").x(mmio.rd32(0x0138u))
                .s(" pc3d=0x").x(mmio.rd32(0x6028u));
            if (elapsed == 40u || elapsed == 90u) {
                usr::KlogLine(ring).s("[pvr-rogue] phase4 status")
                    .s(" bpm=0x").x(mmio.rd32(0x1350u))
                    .s(" bread=0x").x(mmio.rd32(0x1338u))
                    .s(" binval=0x").x(mmio.rd32(0x12A0u))
                    .s(" bctl=0x").x(mmio.rd32(0x12A8u))
                    .s(" bstat=0x").x(mmio.rd32(0x12D0u))
                    .s(" c1340=0x").x(mmio.rd32(0x1340u))
                    .s(" c1348=0x").x(mmio.rd32(0x1348u))
                    .s(" slcst=0x").x(mmio.rd32(0x3820u))
                    .s(" slcidle=0x").x(mmio.rd32(0x3898u))
                    .s(" xpu=0x").x(mmio.rd32(0x0890u))
                    .s(" mc310=0x").x(mmio.rd32(0xF310u))
                    .s(" mc320=0x").x(mmio.rd32(0xF320u))
                    .s(" mc330=0x").x(mmio.rd32(0xF330u))
                    .s(" cat1=0x").x(mmio.rd32(0x1208u))
                    .s(" catidx=0x").x(mmio.rd32(0x1240u))
                    .s(" ev=0x").x(mmio.rd32(0x0130u))
                    .s(" clr=0x").x(mmio.rd32(0x0138u))
                    .s(" r478=0x").x(mmio.rd32(0x0478u))
                    .s(" r480=0x").x(mmio.rd32(0x0480u))
                    .s(" r484=0x").x(mmio.rd32(0x0484u));
                const uint32_t tptr = get32(g_ram.data.va, 0xc003256cu - 0xc0032000u);
                const uint32_t toff = fw::kAuxSysData + 0xdd0u;
                (void)flush_range(ring, aux + toff, 0x40u);
                usr::KlogLine(ring).s("[pvr-rogue] timeoutrec")
                    .s(" ptr=0x").x(tptr)
                    .s(" w=0x").x(get32(aux, toff + 0u))
                    .x(get32(aux, toff + 4u))
                    .x(get32(aux, toff + 8u))
                    .x(get32(aux, toff + 12u))
                    .s(" w2=0x").x(get32(aux, toff + 16u))
                    .x(get32(aux, toff + 20u))
                    .x(get32(aux, toff + 24u))
                    .x(get32(aux, toff + 28u));
            }
        }
        usr::sleep_ms(ring, 1u);
        ++elapsed;
    }
    (void)flush_range(ring, ccb_ctl, fw::kFwCccbCtlSize);
    (void)flush_range(ring, aux + fw::kAuxClearUfo, 4u);
    ccb_read = volatile_get32(ccb_ctl, fw::kFwCccbCtlReadOffset);
    ccb_dep = volatile_get32(ccb_ctl, fw::kFwCccbCtlDepOffset);
    ufo = volatile_get32(aux, fw::kAuxClearUfo);
    fwccb_drain(ring);
    (void)flush_range(ring, g_ram.test_buf.va, 1024u);
    uint32_t word0 = 0;
    uint32_t mismatches = 0;
    for (uint32_t y = 0; y < fw::kClearHeight; ++y) {
        for (uint32_t x = 0; x < fw::kClearWidth; ++x) {
            const uint32_t off = (y * fw::kClearStrideTexels + x) * 4u;
            const uint32_t w = volatile_get32(g_ram.test_buf.va, off);
            if (y == 0 && x == 0) word0 = w;
            if (w != fw::kClearExpectedWord) ++mismatches;
        }
    }

    st.clear_ok = ufo == fw::kClearUfoExpected && mismatches == 0;
    st.clear_submitted = res.ok;
    st.clear_consumed = res.consumed;
    st.clear_slot = res.slot;
    st.clear_rtn = res.rtn;
    st.clear_ufo = ufo;
    st.clear_poll_ms = elapsed;
    st.clear_word0 = word0;
    st.clear_mismatches = mismatches;
    st.clear_ccb_read = ccb_read;
    st.clear_ccb_dep = ccb_dep;
    st.fwccb_drained = g_ram.fwccb_drained;
    log_phase4();
}

void runtime_phase5(abi::IoRing& ring, BootStatus& st) {
    auto log_phase5 = [&]() {
        usr::KlogLine(ring).s("[pvr-rogue] phase5")
            .s(" blit=").s(st.blit_ok ? "ok" : "fail")
            .s(" dst_va=0x").x(static_cast<uint32_t>(fw::kBlitDstVa >> 32), 8)
            .x(static_cast<uint32_t>(fw::kBlitDstVa), 8)
            .s(" mmu=").s(st.blit_mmu_ok ? "ok" : "fail")
            .s(" sync=0x").x(st.blit_mmu_sync)
            .s(" submitted=").u(st.blit_slot != 0xFFFFFFFFu ? 1u : 0u)
            .s(" slot=").u(st.blit_slot)
            .s(" rtn=0x").x(st.blit_rtn)
            .s(" cco_rd=").u(st.blit_ccb_read)
            .s(" cco_dep=").u(st.blit_ccb_dep)
            .s(" ufo=0x").x(st.blit_ufo)
            .s(" word=0x").x(st.blit_word0)
            .s(" mismatch=").u(st.blit_mismatches)
            .s(" poll_ms=").u(st.blit_poll_ms);
    };
    st.blit_slot = 0xFFFFFFFFu;
    if (!g_ram.booted || !g_ram.aux.va || !st.mmu_ready || !st.clear_ok ||
        !st.clear_mmu_ok || !g_ram.mmu_pt.va || !g_ram.mmu_usc_pt.va ||
        !g_ram.pds_buf.va || !g_ram.shader_usc.va) {
        usr::KlogLine(ring).s("[pvr-rogue] phase5: skipped")
            .s(" booted=").u(g_ram.booted ? 1u : 0u)
            .s(" clear=").s(st.clear_ok ? "ok" : "fail")
            .s(" mmu=").u(st.mmu_ready ? 1u : 0u);
        return;
    }
    uint8_t* const aux = g_ram.aux.va;
    auto aux_fw = [](uint32_t off) -> uint32_t {
        return fw::kMipsHeapBase + fw::kAuxHeapOffset + off;
    };

    DmaBlock dst{}, state{};
    if (!alloc_dma(ring, dst, 1u, 0x7131) ||
        !alloc_dma(ring, state, 1u, 0x7132)) {
        usr::KlogLine(ring).s("[pvr-rogue] phase5: DMA allocation failed");
        log_phase5();
        return;
    }
    const uint32_t page_mask = fw::kBlockSize - 1u;
    if ((dst.pa & page_mask) != 0 || (state.pa & page_mask) != 0 ||
        dst.pa >> 40 || state.pa >> 40 ||
        (g_ram.shader_usc.pa + fw::kUscCopyPageOffset) >> 40 ||
        fw::kUscCopyPageOffset / fw::kBlockSize >= g_ram.shader_usc.pages) {
        usr::KlogLine(ring).s("[pvr-rogue] phase5: invalid DMA address/alignment");
        log_phase5();
        return;
    }
    __builtin_memset(dst.va, 0, dst.bytes);
    __builtin_memset(state.va, 0, state.bytes);
    for (uint32_t off = 0; off < dst.bytes; off += 4u) {
        put32(dst.va, off, 0x50565232u);
    }
    for (uint32_t off = 0; off < fw::kBlockSize; off += 4u) {
        put32(g_ram.test_buf.va, off, fw::kBlitPatternBase + (off / 4u));
    }

    // General-heap image/sampler state block (vendor TQ_3DCopyBlitCore alloc 0).
    put32(state.va, 0x00u, 0u);
    put32(state.va, 0x04u, 0x00002400u);
    put32(state.va, 0x08u, 0u);
    put32(state.va, 0x0Cu, 0u);
    put32(state.va, 0x10u, fw::kBlitFormatWord);
    put32(state.va, 0x14u, ((fw::kBlitWidth - 1u) << 16) |
                                ((fw::kBlitHeight - 1u) << 2));
    put32(state.va, 0x18u,
          (static_cast<uint32_t>(fw::kBlitSrcVa & 0x3FFFFu) << 14) |
              ((fw::kBlitStrideTexels - 1u) & 0x3FFFu));
    put32(state.va, 0x1Cu,
          static_cast<uint32_t>(fw::kBlitSrcVa >> 18) | 0x18000000u);

    // PDS page: tex-state descriptor, shader task, pixel event kick, UniTex.
    uint8_t* const pds_page = g_ram.pds_buf.va;
    __builtin_memset(pds_page, 0, fw::kBlockSize);
    put32(pds_page, 0x000u, 0x000C0000u); // General state VA 0x1000c0000
    put32(pds_page, 0x004u, 0x00000001u);
    put32(pds_page, 0x008u, 0x90000008u);
    put32(pds_page, 0x00Cu, 0u);
    put32(pds_page, 0x100u, 0x0004B888u); // USC fragment at 0xE00004b888
    put32(pds_page, 0x104u, 0x00000008u);
    put32(pds_page, 0x120u, 0xF4000002u);
    put32(pds_page, 0x200u, 0x00010040u);
    put32(pds_page, 0x204u, 0u);
    put32(pds_page, 0x208u, static_cast<uint32_t>(fw::kBlitDstVa >> 2));
    put32(pds_page, 0x20Cu,
          0x00081A00u | static_cast<uint32_t>((fw::kBlitDstVa >> 34) & 0x3Fu));
    put32(pds_page, 0x210u, 0x90000002u);
    put32(pds_page, 0x220u, 0xF0040101u);
    put32(pds_page, 0x224u, 0xF4000002u);
    put32(pds_page, 0x300u, 0xF4020000u);
    put32(pds_page, 0x304u, 0xD3000000u);

    uint8_t* const pc = g_ram.mmu_pc.va;
    uint8_t* const pt = g_ram.mmu_pt.va;
    uint8_t* const usc_pt = g_ram.mmu_usc_pt.va;
    const uint32_t pc_i = mmu::pc_index(fw::kBlitSrcVa);
    const uint32_t pd_i = mmu::pd_index(fw::kBlitSrcVa);
    const uint32_t dst_pti = mmu::pt_index(fw::kBlitDstVa);
    const uint32_t state_pti = mmu::pt_index(fw::kBlitStateVa);
    const uint32_t usc_pci = mmu::pc_index(fw::kUscEotVa);
    const uint32_t usc_pdi = mmu::pd_index(fw::kUscEotVa);
    const uint32_t usc_pti = mmu::pt_index(fw::kUscCopyVa);
    if (mmu::pc_index(fw::kBlitDstVa) != pc_i ||
        mmu::pc_index(fw::kBlitStateVa) != pc_i ||
        mmu::pd_index(fw::kBlitDstVa) != pd_i ||
        mmu::pd_index(fw::kBlitStateVa) != pd_i ||
        mmu::pc_index(fw::kUscCopyVa) != usc_pci ||
        mmu::pd_index(fw::kUscCopyVa) != usc_pdi ||
        get32(pc, pc_i * 4u) == 0u ||
        get32(pt, dst_pti * 8u) != 0u || get32(pt, dst_pti * 8u + 4u) != 0u ||
        get32(pt, state_pti * 8u) != 0u || get32(pt, state_pti * 8u + 4u) != 0u ||
        get32(usc_pt, usc_pti * 8u) != 0u || get32(usc_pt, usc_pti * 8u + 4u) != 0u) {
        usr::KlogLine(ring).s("[pvr-rogue] phase5: PT/PC collision");
        log_phase5();
        return;
    }
    put64(pt, dst_pti * 8u, mmu::pte_entry(dst.pa, mmu::kPteSlcBypass));
    put64(pt, state_pti * 8u, mmu::pte_entry(state.pa, mmu::kPteSlcBypass));
    put64(usc_pt, usc_pti * 8u,
          mmu::pte_entry(g_ram.shader_usc.pa + fw::kUscCopyPageOffset, 0u));

    (void)flush_range(ring, dst.va, dst.bytes);
    (void)flush_range(ring, state.va, state.bytes);
    (void)flush_range(ring, g_ram.test_buf.va, g_ram.test_buf.bytes);
    (void)flush_range(ring, pds_page, g_ram.pds_buf.bytes);
    (void)flush_range(ring, pt, g_ram.mmu_pt.bytes);
    (void)flush_range(ring, usc_pt, g_ram.mmu_usc_pt.bytes);

    uint8_t* const sync_ptr = aux + fw::kAuxMmuCacheSync;
    (void)flush_range(ring, sync_ptr, 4u);
    const uint32_t cur_sync = volatile_get32(aux, fw::kAuxMmuCacheSync);
    const uint32_t next_sync = cur_sync + 1u;
    uint8_t cache_cmd[fw::kKccbCmdSize]{};
    put32(cache_cmd, 0, fw::kKccbCmdMmucache);
    put32(cache_cmd, fw::kKccbMmucacheFlagsOffset, fw::kKccbMmucacheFlagsAll);
    put32(cache_cmd, fw::kKccbMmucacheSyncOffset, aux_fw(fw::kAuxMmuCacheSync));
    put32(cache_cmd, fw::kKccbMmucacheUpdateOffset, next_sync);
    (void)kccb_submit(ring, cache_cmd, sizeof(cache_cmd), 500u);
    uint32_t sync = 0;
    uint32_t mmu_elapsed = 0;
    for (;;) {
        (void)flush_range(ring, sync_ptr, 4u);
        sync = volatile_get32(aux, fw::kAuxMmuCacheSync);
        if (sync == next_sync || mmu_elapsed >= 500u) break;
        usr::sleep_ms(ring, 1u);
        ++mmu_elapsed;
    }
    st.blit_mmu_ok = sync == next_sync;
    st.blit_mmu_sync = sync;
    if (!st.blit_mmu_ok) {
        log_phase5();
        return;
    }

    uint8_t* const ccb = aux + fw::kAuxClientCcb;
    uint8_t* const ccb_ctl = aux + fw::kAuxClientCcbCtl;
    (void)flush_range(ring, ccb_ctl, fw::kFwCccbCtlSize);
    const uint32_t ccb_base = volatile_get32(ccb_ctl, fw::kFwCccbCtlReadOffset);
    const uint32_t tq_off = ccb_base;
    const uint32_t upd_off = tq_off + 0xB0u;
    if (upd_off + 0x18u > fw::kAuxClientCcbBytes) {
        usr::KlogLine(ring).s("[pvr-rogue] phase5: CCB ring full");
        log_phase5();
        return;
    }
    __builtin_memset(ccb + tq_off, 0, (upd_off + 0x18u) - tq_off);
    put32(ccb, tq_off + fw::kFwCcbHeaderType, fw::kFwCcbCmdTq3D);
    put32(ccb, tq_off + fw::kFwCcbHeaderSizeField, 160u);
    put32(ccb, tq_off + fw::kFwCcbHeaderExtJobRef, 0u);
    put32(ccb, tq_off + fw::kFwCcbHeaderIntJobRef, 0u);
    const uint32_t regs = tq_off + 0x18u;
    put32(ccb, regs + 0x00u, 0x00000200u); // BGOBJVALS
    put32(ccb, regs + 0x04u, 0x00001FF8u); // USC_PIXEL_OUTPUT_CTRL
    put32(ccb, regs + 0x08u, 0u);          // CLEAR0
    put32(ccb, regs + 0x0Cu, 0u);          // CLEAR1
    put32(ccb, regs + 0x10u, 0u);          // CLEAR2
    put32(ccb, regs + 0x14u, 0u);          // CLEAR3
    put32(ccb, regs + 0x18u, 0x00010001u); // ISP_MTILE_SIZE
    put32(ccb, regs + 0x1Cu, 0u);          // ISP_RENDER_ORIGIN
    put32(ccb, regs + 0x20u, 0x00023000u); // ISP_CTL
    put32(ccb, regs + 0x24u, 0u);          // ISP_AA
    put32(ccb, regs + 0x28u, 0x00000202u); // EVENT_PIXEL_PDS_INFO
    put32(ccb, regs + 0x2Cu, 0x00010220u); // EVENT_PIXEL_PDS_CODE
    put32(ccb, regs + 0x30u, 0x00010200u); // EVENT_PIXEL_PDS_DATA
    put32(ccb, regs + 0x34u, 0x00000003u); // ISP_RENDER
    put32(ccb, regs + 0x38u, 0u);          // ISP_RGN
    put32(ccb, regs + 0x3Cu, 0x000F000Fu); // FRAG_SCREEN
    put64(ccb, regs + 0x40u, 0x0001030000010100ull); // PDS_BGND0_BASE
    put64(ccb, regs + 0x48u, 0x0001000000000000ull); // PDS_BGND1_BASE
    put64(ccb, regs + 0x50u, 0x0080000000010001ull); // PDS_BGND3_SIZEINFO
    put64(ccb, regs + 0x58u, 0ull);                  // ISP_MTILE_BASE
    put64(ccb, regs + 0x60u, 0x0200001C96800000ull); // PBE_WORDX_MRTY[0]
    put64(ccb, regs + 0x68u, 0x0000000F0000000Full); // PBE_WORDX_MRTY[1]
    put32(ccb, regs + 0x98u, 0u); // ui32Flags
    put32(ccb, regs + 0x9Cu, 0u); // pad

    put32(ccb, upd_off + fw::kFwCcbHeaderType, fw::kFwCcbCmdUpdate);
    put32(ccb, upd_off + fw::kFwCcbHeaderSizeField, 8u);
    put32(ccb, upd_off + fw::kFwCcbHeaderExtJobRef, 0u);
    put32(ccb, upd_off + fw::kFwCcbHeaderIntJobRef, 0u);
    put32(ccb, upd_off + 0x10u + fw::kFwUfoAddr, aux_fw(fw::kAuxClearUfo));
    put32(ccb, upd_off + 0x10u + fw::kFwUfoValue, fw::kClearUfoExpected);
    put32(aux, fw::kAuxClearUfo, fw::kClearUfoSentinel);
    (void)flush_range(ring, ccb + tq_off, (upd_off + 0x18u) - tq_off);
    (void)flush_range(ring, ccb_ctl, fw::kFwCccbCtlSize);
    (void)flush_range(ring, aux + fw::kAuxClearUfo, 4u);

    program_exec_bases(Mmio{g_ram.mmio_va});
    uint8_t cmd[fw::kKccbCmdSize]{};
    put32(cmd, 0, fw::kKccbCmdKick);
    put32(cmd, fw::kKccbKickContextOffset, aux_fw(fw::kAuxFwTdmCtx));
    put32(cmd, fw::kKccbKickCwOffOffset, upd_off + 0x18u);
    put32(cmd, fw::kKccbKickCwWrapOffset, fw::kAuxClientCcbBytes - 1u);
    put32(cmd, fw::kKccbKickNumCleanupOffset, 0u);
    const KccbResult res = kccb_submit(ring, cmd, sizeof(cmd), 500u);
    st.blit_slot = res.slot;
    st.blit_rtn = res.rtn;

    uint32_t ccb_read = 0;
    uint32_t ccb_dep = 0;
    uint32_t ufo = 0;
    uint32_t elapsed = 0;
    for (;;) {
        (void)flush_range(ring, ccb_ctl, fw::kFwCccbCtlSize);
        (void)flush_range(ring, aux + fw::kAuxClearUfo, 4u);
        ccb_read = volatile_get32(ccb_ctl, fw::kFwCccbCtlReadOffset);
        ccb_dep = volatile_get32(ccb_ctl, fw::kFwCccbCtlDepOffset);
        ufo = volatile_get32(aux, fw::kAuxClearUfo);
        if (ufo == fw::kClearUfoExpected || elapsed >= 1000u) break;
        usr::sleep_ms(ring, 1u);
        ++elapsed;
    }
    fwccb_drain(ring);
    (void)flush_range(ring, dst.va, 1024u);
    uint32_t word0 = 0;
    uint32_t mismatches = 0;
    for (uint32_t y = 0; y < fw::kBlitHeight; ++y) {
        for (uint32_t x = 0; x < fw::kBlitWidth; ++x) {
            const uint32_t off = (y * fw::kBlitStrideTexels + x) * 4u;
            const uint32_t w = volatile_get32(dst.va, off);
            if (y == 0 && x == 0) word0 = w;
            if (w != fw::kBlitPatternBase + (off / 4u)) ++mismatches;
        }
    }
    st.blit_ok = ufo == fw::kClearUfoExpected && mismatches == 0;
    st.blit_ufo = ufo;
    st.blit_poll_ms = elapsed;
    st.blit_word0 = word0;
    st.blit_mismatches = mismatches;
    st.blit_ccb_read = ccb_read;
    st.blit_ccb_dep = ccb_dep;
    log_phase5();
    if (!st.blit_ok) {
        const Mmio mmio{g_ram.mmio_va};
        usr::KlogLine(ring).s("[pvr-rogue] base regs")
            .s(" r610=0x").x(static_cast<uint32_t>(mmio.rd64(0x610u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x610u)))
            .s(" r618=0x").x(static_cast<uint32_t>(mmio.rd64(0x618u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x618u)))
            .s(" r620=0x").x(static_cast<uint32_t>(mmio.rd64(0x620u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x620u)))
            .s(" r4008=0x").x(static_cast<uint32_t>(mmio.rd64(0x4008u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x4008u)))
            .s(" r4010=0x").x(static_cast<uint32_t>(mmio.rd64(0x4010u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x4010u)))
            .s(" r4028=0x").x(static_cast<uint32_t>(mmio.rd64(0x4028u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0x4028u)));
        const uint64_t b0req = mmio.rd64(0x12B8u);
        const uint64_t b1req = mmio.rd64(0x12C8u);
        usr::KlogLine(ring).s("[pvr-rogue] phase5 fault")
            .s(" b0mmu=0x").x(mmio.rd32(0x12B0u))
            .s(" b0req=0x").x(static_cast<uint32_t>(b0req >> 32)).x(static_cast<uint32_t>(b0req))
            .s(" b1mmu=0x").x(mmio.rd32(0x12C0u))
            .s(" b1req=0x").x(static_cast<uint32_t>(b1req >> 32)).x(static_cast<uint32_t>(b1req))
            .s(" mmu0=0x").x(static_cast<uint32_t>(mmio.rd64(0xE150u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0xE150u)))
            .s(" mmu1=0x").x(static_cast<uint32_t>(mmio.rd64(0xE158u) >> 32)).x(static_cast<uint32_t>(mmio.rd64(0xE158u)));
        uint8_t* const hwr = g_ram.aux.va + fw::kAuxHwrInfoBuf;
        (void)flush_range(ring, hwr, fw::kHwrInfoBufSize);
        usr::KlogLine(ring).s("[pvr-rogue] hwr")
            .s(" wridx=").u(get32(hwr, 2180u))
            .s(" cnt=").u(get32(hwr, 2176u));
        for (uint32_t i = 0; i < 16u; ++i) {
            const uint32_t base = i * 136u;
            const uint32_t type = get32(hwr, base + 72u);
            const uint32_t dm = get32(hwr, base + 76u);
            const uint32_t num = get32(hwr, base + 60u);
            if (type == 0u && dm == 0u && num == 0u) continue;
            usr::KlogLine(ring).s("[pvr-rogue] hwr[").u(i).s("]")
                .s(" num=").u(num)
                .s(" dm=").u(dm)
                .s(" type=").u(type)
                .s(" frame=").u(get32(hwr, base + 48u))
                .s(" event=0x").x(get32(hwr, base + 64u))
                .s(" rec=0x").x(get32(hwr, base + 68u))
                .s(" d0=0x").x(get32(hwr, base + 4u)).x(get32(hwr, base + 0u))
                .s(" d1=0x").x(get32(hwr, base + 12u)).x(get32(hwr, base + 8u))
                .s(" d2=0x").x(get32(hwr, base + 20u)).x(get32(hwr, base + 16u));
        }
        const uint32_t pat = get32(g_ram.shader_usc.va, fw::kUscCopyPageOffset + 0x888u);
        usr::KlogLine(ring).s("[pvr-rogue] phase5 uscpage")
            .s(" w0=0x").x(pat)
            .s(" w1=0x").x(get32(g_ram.shader_usc.va, fw::kUscCopyPageOffset + 0x88Cu));
    }
}

RogueDevice g_dev{};
bool g_dev_valid = false;

void fill_rogue_device() {
    g_dev = RogueDevice{};
    g_dev.mmio_va = g_ram.mmio_va;
    g_dev.mmio_size = g_ram.mmio_size;
    g_dev.irq = g_ram.irq;
    g_dev.aux = g_ram.aux.va;
    g_dev.aux_pa = g_ram.aux.pa;
    g_dev.aux_bytes = g_ram.aux.bytes;
    g_dev.kccb_ctl = g_ram.kccb_ctl;
    g_dev.kccb = g_ram.kccb;
    g_dev.kccb_rtn = g_ram.kccb_rtn;
    g_dev.fwccb_ctl = g_ram.fwccb_ctl;
    g_dev.fwccb = g_ram.fwccb;
    if (g_ram.aux.va) {
        g_dev.client_ccb = g_ram.aux.va + fw::kAuxClientCcb;
        g_dev.client_ccb_ctl = g_ram.aux.va + fw::kAuxClientCcbCtl;
    }
    g_dev.mmu_pc = g_ram.mmu_pc.va;
    g_dev.mmu_pc_pa = g_ram.mmu_pc.pa;
    g_dev.mmu_pc_bytes = g_ram.mmu_pc.bytes;
    g_dev.mmu_pds_pt = g_ram.mmu_pds_pt.va;
    g_dev.mmu_usc_pt = g_ram.mmu_usc_pt.va;
    g_dev.pds = g_ram.pds_buf.va;
    g_dev.pds_pa = g_ram.pds_buf.pa;
    g_dev.pds_bytes = g_ram.pds_buf.bytes;
    g_dev.usc_eot = g_ram.usc_eot.va;
    g_dev.usc_eot_pa = g_ram.usc_eot.pa;
    g_dev.usc_eot_bytes = g_ram.usc_eot.bytes;
    g_dev.shader_cli = g_ram.shader_cli.va;
    g_dev.shader_cli_pa = g_ram.shader_cli.pa;
    g_dev.shader_cli_pages = g_ram.shader_cli.pages;
    g_dev.shader_usc = g_ram.shader_usc.va;
    g_dev.shader_usc_pa = g_ram.shader_usc.pa;
    g_dev.shader_usc_pages = g_ram.shader_usc.pages;
    g_dev_valid = g_ram.booted;
}

bool g_runtime_ok = false;

void runtime_selftest(abi::IoRing& ring) {
    g_runtime_ok = false;
    if (!rt::init(ring)) {
        usr::KlogLine(ring).s("[pvr-rogue] phase6 rt init failed");
        return;
    }
    struct Case { uint32_t w, h, stride, color; };
    const Case cases[] = {
        {16u, 16u, 16u, 0xff4080ffu},
        {64u, 64u, 64u, 0xff4080ffu},
        {256u, 128u, 320u, 0x80123456u},
        {1280u, 1024u, 1280u, 0xff112233u},
    };
    bool all_ok = true;
    for (const Case& c : cases) {
        const uint32_t bytes = c.stride * c.h * 4u;
        uint64_t off = 0;
        uint8_t* cpu = nullptr;
        if (!rt::sys_take(bytes, off, cpu)) {
            usr::KlogLine(ring).s("[pvr-rogue] phase6 sys_take failed")
                .s(" w=").u(c.w).s(" h=").u(c.h).s(" bytes=").u(bytes);
            all_ok = false;
            continue;
        }
        volatile uint32_t* p = reinterpret_cast<volatile uint32_t*>(cpu);
        for (uint32_t i = 0; i < bytes / 4u; ++i) p[i] = 0x50565232u ^ i;
        asm volatile("fence iorw, iorw" ::: "memory");
        uint64_t gva = 0;
        const bool mapped = rt::host_to_gpu(reinterpret_cast<uintptr_t>(cpu), bytes, gva);
        const bool ok = mapped && rt::submit_clear_rgba8(gva, c.w, c.h, c.stride * 4u, c.color);
        uint32_t mismatches = 0;
        uint32_t word0 = 0;
        uint32_t matches = 0;
        uint32_t min_x = 0xffffffffu, max_x = 0, min_y = 0xffffffffu, max_y = 0;
        uint32_t row0_matches = 0;
        if (ok) {
            for (uint32_t y = 0; y < c.h; ++y) {
                for (uint32_t x = 0; x < c.w; ++x) {
                    const uint32_t w = p[y * c.stride + x];
                    if (y == 0 && x == 0) word0 = w;
                    if (w == c.color) {
                        ++matches;
                        if (x < min_x) min_x = x;
                        if (x > max_x) max_x = x;
                        if (y < min_y) min_y = y;
                        if (y > max_y) max_y = y;
                        if (y == 0) ++row0_matches;
                    } else {
                        ++mismatches;
                    }
                }
            }
        }
        usr::KlogLine(ring).s("[pvr-rogue] phase6 clear=")
            .s(ok && mismatches == 0 ? "ok" : "fail")
            .s(" w=").u(c.w).s(" h=").u(c.h).s(" stride=").u(c.stride)
            .s(" off=0x").x(static_cast<uint32_t>(off >> 32)).x(static_cast<uint32_t>(off))
            .s(" gva=0x").x(static_cast<uint32_t>(gva >> 32)).x(static_cast<uint32_t>(gva))
            .s(" word=0x").x(word0).s(" mismatch=").u(mismatches)
            .s(" match=").u(matches).s(" row0=").u(row0_matches)
            .s(" xr=").u(min_x).s("..").u(max_x).s(" yr=").u(min_y).s("..").u(max_y);
        if (!ok || mismatches != 0) all_ok = false;
        rt::sys_give(off);
    }
    // Repeated TQ_3D submissions cross the 8 KiB client CCB wrap.  Sixteen
    // byte PADDING headers must let the firmware wrap cleanly.
    uint64_t wrap_off = 0;
    uint8_t* wrap_cpu = nullptr;
    bool wrap_ok = rt::sys_take(16u * 16u * 4u, wrap_off, wrap_cpu);
    if (wrap_ok) {
        volatile uint32_t* const p = reinterpret_cast<volatile uint32_t*>(wrap_cpu);
        for (uint32_t i = 0; i < 16u * 16u; ++i) p[i] = 0x50565232u;
        uint64_t gva = 0;
        wrap_ok = rt::host_to_gpu(reinterpret_cast<uintptr_t>(wrap_cpu), 16u * 16u * 4u, gva);
        for (uint32_t i = 0; wrap_ok && i < 45u; ++i) {
            const uint32_t color = 0xff000000u | (i * 0x00010203u);
            if (!rt::submit_clear_rgba8(gva, 16u, 16u, 16u * 4u, color)) {
                usr::KlogLine(ring).s("[pvr-rogue] phase6 wrap failed at ").u(i);
                wrap_ok = false;
                break;
            }
            if (p[0] != color || p[255] != color) wrap_ok = false;
        }
        usr::KlogLine(ring).s("[pvr-rogue] phase6 wrap=").s(wrap_ok ? "ok" : "fail");
        rt::sys_give(wrap_off);
        if (!wrap_ok) all_ok = false;
    } else {
        all_ok = false;
    }
    if (all_ok) (void)tri::selftest(ring);
    g_runtime_ok = all_ok;
}

} // namespace

const char* boot_phase_name(BootPhase phase) {
    switch (phase) {
        case BootPhase::kNotAttempted: return "not-attempted";
        case BootPhase::kNoFirmware: return "no-firmware";
        case BootPhase::kBadFirmware: return "bad-firmware";
        case BootPhase::kNoMemory: return "no-memory";
        case BootPhase::kBootTimeout: return "boot-timeout";
        case BootPhase::kBooted: return "booted";
        case BootPhase::kError: return "error";
    }
    return "unknown";
}

void boot_firmware(abi::IoRing& ring, uintptr_t mmio_va, uint32_t mmio_size,
                   uint32_t irq, BootStatus& st) {
    usr::KlogLine(ring).s("[pvr-rogue] p4v-marker");
    st = BootStatus{};
    g_ram = BootRam{};
    if (mmio_va == 0 || mmio_size < fw::kRegMipsDebugConfig + 4u) {
        st.phase = BootPhase::kError;
        usr::KlogLine(ring).s("[pvr-rogue] boot: invalid mmio mapping")
            .s(" va=0x").x(static_cast<uint32_t>(mmio_va >> 32))
            .x(static_cast<uint32_t>(mmio_va))
            .s(" size=0x").x(mmio_size);
        return;
    }

    usr::Vec<char> fw_raw;
    const char* fw_path = nullptr;
    if (!read_first(ring, kFwPaths, sizeof(kFwPaths) / sizeof(kFwPaths[0]), fw_raw, &fw_path)) {
        st.phase = BootPhase::kNoFirmware;
        usr::KlogLine(ring).s("[pvr-rogue] boot: firmware image not found");
        return;
    }

    const uint8_t* fw_data = reinterpret_cast<const uint8_t*>(fw_raw.data());
    const size_t fw_bytes = fw_raw.size() ? fw_raw.size() - 1u : 0u; // read_all appends NUL
    fw::Image image{};
    const char* why = nullptr;
    if (!fw::parse_fw(fw_data, fw_bytes, image, &why)) {
        st.phase = BootPhase::kBadFirmware;
        usr::KlogLine(ring).s("[pvr-rogue] boot: bad firmware ").s(fw_path)
            .s(": ").s(why ? why : "parse error");
        return;
    }
    st.fw_major = image.fw_version_major;
    st.fw_minor = image.fw_version_minor;
    st.fw_build = image.fw_version_build;

    usr::KlogLine(ring).s("[pvr-rogue] fw ").s(fw_path)
        .s(" version=").u(image.fw_version_major).s(".").u(image.fw_version_minor)
        .s(" build=").u(image.fw_version_build)
        .s(" bvnc=0x").x(static_cast<uint32_t>(image.bvnc >> 32))
        .x(static_cast<uint32_t>(image.bvnc))
        .s(" code=0x").x(image.code_size)
        .s(" data=0x").x(image.data_size)
        .s(" data_off=0x").x(image.data_heap_offset);

    // Shader firmware is not required for the boot handshake, but validate it
    // when present so bring-up catches a mismatched upload early.
    {
        usr::Vec<char> sh_raw;
        const char* sh_path = nullptr;
        if (read_first(ring, kShaderPaths, sizeof(kShaderPaths) / sizeof(kShaderPaths[0]), sh_raw, &sh_path)) {
            const size_t sh_bytes = sh_raw.size() ? sh_raw.size() - 1u : 0u;
            fw::ShaderHeader sh{};
            if (fw::parse_shader(reinterpret_cast<const uint8_t*>(sh_raw.data()), sh_bytes, sh, &why)) {
                st.shader_ok = true;
                st.shader_version = sh.version;
                st.shader_bytes = static_cast<uint32_t>(sh_bytes);
                usr::KlogLine(ring).s("[pvr-rogue] shader ").s(sh_path)
                    .s(" version=0x").x(sh.version).s(" bytes=").u(st.shader_bytes);
                (void)load_shader_memory(ring, reinterpret_cast<const uint8_t*>(sh_raw.data()),
                                         sh_bytes, sh, st);
            } else {
                usr::KlogLine(ring).s("[pvr-rogue] bad shader ").s(sh_path)
                    .s(": ").s(why ? why : "parse error");
            }
        } else {
            usr::KlogLine(ring).s("[pvr-rogue] shader image not found (boot continues)");
        }
    }

    if (image.code_size > fw::kAuxHeapOffset ||
        image.data_heap_offset > fw::kAuxHeapOffset ||
        image.data_size > fw::kAuxHeapOffset - image.data_heap_offset) {
        st.phase = BootPhase::kBadFirmware;
        usr::KlogLine(ring).s("[pvr-rogue] boot: firmware heap layout overlaps auxiliary area");
        return;
    }

    const uint32_t code_pages = (image.code_size + fw::kBlockSize - 1u) / fw::kBlockSize;
    const uint32_t data_pages = (image.data_size + fw::kBlockSize - 1u) / fw::kBlockSize;
    const uint32_t config_pages = fw::kFwConfigHeapSize / fw::kBlockSize;
    const uint32_t pt_pages = (fw::kMipsPtBytes + 3u * fw::kBlockSize) / fw::kBlockSize; // 11 pages for 16 KiB alignment

    DmaBlock code{}, data{}, aux{}, config{}, pt_block{};
    if (!alloc_dma(ring, code, code_pages, 0x7101) ||
        !alloc_dma(ring, data, data_pages, 0x7102) ||
        !alloc_dma(ring, aux, fw::kAuxBlockPages, 0x7103) ||
        !alloc_dma(ring, config, config_pages, 0x7104) ||
        !alloc_dma(ring, pt_block, pt_pages, 0x7105)) {
        st.phase = BootPhase::kNoMemory;
        usr::KlogLine(ring).s("[pvr-rogue] boot: DMA allocation failed")
            .s(" code_pages=").u(code_pages)
            .s(" data_pages=").u(data_pages)
            .s(" config_pages=").u(config_pages)
            .s(" pt_pages=").u(pt_pages);
        return;
    }

    g_ram.mmio_va = mmio_va;
    g_ram.mmio_size = mmio_size;
    g_ram.irq = irq;
    g_ram.code = code;
    g_ram.data = data;
    g_ram.aux = aux;
    g_ram.config = config;
    g_ram.pt_block = pt_block;

    const uint64_t pt_align = (uint64_t{1} << fw::kMipsPtLog2PageSize) - 1u;
    const uint64_t pt_pa = (pt_block.pa + pt_align) & ~pt_align;
    const uint32_t pt_off = static_cast<uint32_t>(pt_pa - pt_block.pa);
    uint8_t* const pt = pt_block.va + pt_off;
    if (pt_off + fw::kMipsPtBytes > pt_block.bytes) {
        st.phase = BootPhase::kError;
        usr::KlogLine(ring).s("[pvr-rogue] boot: page table alignment overflow");
        return;
    }

    if (!fw::load_elf(fw_data, fw_bytes, image, code.va, code.bytes, data.va, data.bytes, &why)) {
        st.phase = BootPhase::kBadFirmware;
        usr::KlogLine(ring).s("[pvr-rogue] boot: ELF load failed: ").s(why ? why : "error");
        return;
    }

    // Build the MIPS page table for the 32 MiB firmware heap.
    __builtin_memset(pt, 0, fw::kMipsPtBytes);
    auto map_block = [&](uint32_t heap_off, const DmaBlock& b) -> bool {
        const uint32_t first = fw::mips_pt_index(heap_off);
        if ((heap_off & (fw::kBlockSize - 1u)) != 0 || first + b.pages > fw::kMipsPtEntries) return false;
        for (uint32_t i = 0; i < b.pages; ++i) {
            const uint32_t pte = fw::mips_pte(b.pa + static_cast<uint64_t>(i) * fw::kBlockSize);
            __builtin_memcpy(pt + (first + i) * 4u, &pte, sizeof(pte)); // target is little-endian too
        }
        return true;
    };
    if (!map_block(0u, code) ||
        !map_block(image.data_heap_offset, data) ||
        !map_block(fw::kAuxHeapOffset, aux) ||
        !map_block(fw::kFwConfigHeapOffset, config)) {
        st.phase = BootPhase::kError;
        usr::KlogLine(ring).s("[pvr-rogue] boot: page table population failed");
        return;
    }

    const fw::LayoutEntry* boot_data_le = image.find(fw::kMipsBootData);
    const fw::LayoutEntry* stack_le = image.find(fw::kMipsStack);
    const fw::LayoutEntry* exc_le = image.find(fw::kMipsExceptionsCode);
    const fw::LayoutEntry* boot_le = image.find(fw::kMipsBootCode);
    if (!boot_data_le || !stack_le || !exc_le || !boot_le) {
        st.phase = BootPhase::kBadFirmware;
        return;
    }
    g_ram.stack_off = stack_le->alloc_offset;
    const uint32_t boot_data_off = boot_data_le->alloc_offset;
    uint8_t* const boot_cfg = data.va + boot_data_off;
    put64(boot_cfg, fw::kBootDataStackPhys, data.pa + stack_le->alloc_offset);
    put64(boot_cfg, fw::kBootDataRegBase, fw::kRegBasePhys);
    put64(boot_cfg, fw::kBootDataPtPhys + 0u, pt_pa);
    put64(boot_cfg, fw::kBootDataPtPhys + 8u,
          pt_pa + (uint64_t{1} << fw::kMipsPtLog2PageSize));
    put64(boot_cfg, fw::kBootDataPtPhys + 16u, 0);
    put64(boot_cfg, fw::kBootDataPtPhys + 24u, 0);
    put32(boot_cfg, fw::kBootDataPtLog2PageSize, fw::kMipsPtLog2PageSize);
    put32(boot_cfg, fw::kBootDataPtNumPages, fw::kMipsPtNumPages);
    put32(boot_cfg, fw::kBootDataReserved1, 0);
    put32(boot_cfg, fw::kBootDataReserved2, 0);

    auto fw_addr = [](uint32_t heap_off) -> uint32_t {
        return fw::kMipsHeapBase + heap_off;
    };
    auto aux_fw = [&](uint32_t off) -> uint32_t {
        return fw_addr(fw::kAuxHeapOffset + off);
    };

    // Config heap objects.
    uint8_t* const conn = config.va + fw::kConfigConnectionCtlOffset;
    uint8_t* const osinit = config.va + fw::kConfigOsInitOffset;
    uint8_t* const sysinit = config.va + fw::kConfigSysInitOffset;
    __builtin_memset(conn, 0, fw::kConnSize);
    __builtin_memset(osinit, 0, fw::kOsInitSize);
    __builtin_memset(sysinit, 0, fw::kSysInitSize);

    put32(osinit, fw::kOsInitKccbCtl, aux_fw(fw::kAuxKccbCtl));
    put32(osinit, fw::kOsInitKccb, aux_fw(fw::kAuxKccb));
    put32(osinit, fw::kOsInitKccbRtn, aux_fw(fw::kAuxKccbRtn));
    put32(osinit, fw::kOsInitFwccbCtl, aux_fw(fw::kAuxFwccbCtl));
    put32(osinit, fw::kOsInitFwccb, aux_fw(fw::kAuxFwccb));
    put32(osinit, fw::kOsInitWorkEstCtl, 0);
    put32(osinit, fw::kOsInitWorkEstCcb, 0);
    put32(osinit, fw::kOsInitHwrInfoBuf, aux_fw(fw::kAuxHwrInfoBuf));
    put32(osinit, fw::kOsInitHwrDebugDumpLimit, 0);
    put32(osinit, fw::kOsInitOsData, aux_fw(fw::kAuxOsData));
    const uint32_t comp = fw::kOsInitCompChecks;
    put32(osinit, comp + fw::kCompHwBvnc + fw::kCompBvncLayout, fw::kCompLayoutVersion);
    put32(osinit, comp + fw::kCompFwBvnc + fw::kCompBvncLayout, fw::kCompLayoutVersion);

    // Auxiliary main-heap structures.
    uint8_t* const aux_va = aux.va;
    __builtin_memset(aux_va, 0, aux.bytes);
    for (uint32_t off = 0; off < fw::kBlockSize; off += 4u) {
        put32(aux_va, fw::kAuxFaultPage + off, 0xDEADBEE0u);
    }

    uint8_t* const osdata = aux_va + fw::kAuxOsData;
    put32(osdata, fw::kOsDataFwConfigFlags, fw::kOsDataConfigFlagsValue);
    put32(osdata, fw::kOsDataPowerSync, aux_fw(fw::kAuxPowerSync));

    uint8_t* const sysdata = aux_va + fw::kAuxSysData;
    put32(sysdata, fw::kSysDataConfigFlags, fw::kSysDataConfigFlagsValue);
    put32(sysdata, fw::kSysDataPowState, fw::kSysDataPowOff);

    uint8_t* const runtime = aux_va + fw::kAuxRuntimeCfg;
    put32(runtime, fw::kRuntimeActivePmLatency, fw::kDefaultActivePmLatencyMs);
    put32(runtime, fw::kRuntimeCfgFlags, 0);
    put32(runtime, fw::kRuntimeActivePmPersistent, 1);
    put32(runtime, fw::kRuntimeCoreClockSpeed, fw::kDefaultCoreClockHz);
    put32(runtime, fw::kRuntimeDefaultDusts, fw::kDefaultDusts);
    put32(runtime, fw::kRuntimePhrMode, 0);
    put32(runtime, fw::kRuntimeHcsDeadline, fw::kDefaultHcsDeadlineMs);
    put32(runtime, fw::kRuntimeWdgPeriod, 0); // no watchdog in bring-up
    put32(runtime, fw::kRuntimeDriverPriority, 0);
    put32(runtime, fw::kRuntimeDriverIsolation, 0);
    put32(runtime, fw::kRuntimeHwPerfBuf, 0);

    uint8_t* const kccb_ctl = aux_va + fw::kAuxKccbCtl;
    put32(kccb_ctl, fw::kCcbCtlWriteOffset, 0);
    put32(kccb_ctl, fw::kCcbCtlReadOffset, 0);
    put32(kccb_ctl, fw::kCcbCtlWrapMask, fw::kKccbNumCmds - 1u);
    put32(kccb_ctl, fw::kCcbCtlCmdSize, fw::kKccbCmdSize);

    uint8_t* const fwccb_ctl = aux_va + fw::kAuxFwccbCtl;
    put32(fwccb_ctl, fw::kCcbCtlWriteOffset, 0);
    put32(fwccb_ctl, fw::kCcbCtlReadOffset, 0);
    put32(fwccb_ctl, fw::kCcbCtlWrapMask, fw::kFwccbNumCmds - 1u);
    put32(fwccb_ctl, fw::kCcbCtlCmdSize, fw::kFwccbCmdSize);

    g_ram.kccb_ctl = kccb_ctl;
    g_ram.kccb = aux_va + fw::kAuxKccb;
    g_ram.kccb_rtn = aux_va + fw::kAuxKccbRtn;
    g_ram.fwccb_ctl = fwccb_ctl;
    g_ram.fwccb = aux_va + fw::kAuxFwccb;

    // SYSINIT.
    put64(sysinit, fw::kSysInitFaultPhys, aux.pa + fw::kAuxFaultPage);
    put64(sysinit, fw::kSysInitPdsExecBase, fw::kPdsExecHeapBase);
    put64(sysinit, fw::kSysInitUscExecBase, fw::kUscExecHeapBase);
    put64(sysinit, fw::kSysInitFbcdcBase, fw::kFbcdcHeapBase);
    put64(sysinit, fw::kSysInitFbcdcLargeBase, fw::kFbcdcLargeHeapBase);
    put64(sysinit, fw::kSysInitTextureHeapBase, fw::kTextureHeapBase);
    put32(sysinit, fw::kSysInitRuntimeCfg, aux_fw(fw::kAuxRuntimeCfg));
    put32(sysinit, fw::kSysInitTraceBufCtl, aux_fw(fw::kAuxTraceBuf));
    put32(sysinit, fw::kSysInitFwSysData, aux_fw(fw::kAuxSysData));
    put32(sysinit, fw::kSysInitGpuUtilCb, aux_fw(fw::kAuxGpuUtil));
    put32(sysinit, fw::kSysInitAlignChecks, 0);
    put32(sysinit, fw::kSysInitInitialCoreClockSpeed, fw::kDefaultCoreClockHz);
    put32(sysinit, fw::kSysInitInitialActivePmLatency, fw::kDefaultActivePmLatencyMs);
    put32(sysinit, fw::kSysInitFirmwareStarted, 0);
    put32(sysinit, fw::kSysInitMarkerVal, 1);
    put32(sysinit, fw::kSysInitFirmwareStartedTimestamp, 0);
    put32(sysinit, fw::kSysInitJonesDisableMask, 0);
    put32(sysinit, fw::kSysInitFirmwarePerf, 0);
    put32(sysinit, fw::kSysInitCoreClockRate, 0);
    put32(sysinit, fw::kSysInitGpioValidationMode, 0);
    put32(sysinit, fw::kSysInitTfbcCompressionControl, 0);

    // Make all firmware memory visible to the GPU before releasing reset.
    flush_range(ring, code.va, code.bytes);
    flush_range(ring, data.va, data.bytes);
    flush_range(ring, aux.va, aux.bytes);
    flush_range(ring, config.va, config.bytes);
    flush_range(ring, pt_block.va, pt_block.bytes);

    const uint64_t boot_code_pa = code.pa + boot_le->alloc_offset;
    const uint64_t boot_data_pa = data.pa + boot_data_le->alloc_offset;
    const uint64_t exception_code_pa = code.pa + exc_le->alloc_offset;

    const Mmio mmio{mmio_va};
    usr::KlogLine(ring).s("[pvr-rogue] boot: starting MIPS fw")
        .s(" code_pa=0x").x(static_cast<uint32_t>(boot_code_pa >> 32))
        .x(static_cast<uint32_t>(boot_code_pa))
        .s(" data_pa=0x").x(static_cast<uint32_t>(boot_data_pa >> 32))
        .x(static_cast<uint32_t>(boot_data_pa))
        .s(" pt_pa=0x").x(static_cast<uint32_t>(pt_pa >> 32))
        .x(static_cast<uint32_t>(pt_pa));
    start_mips_gpu(ring, mmio, boot_code_pa, boot_data_pa, exception_code_pa);

    uint32_t flag = 0;
    const bool started = wait_sysinit_flag(ring, config.va + fw::kConfigSysInitOffset,
                                           fw::kSysInitFirmwareStarted, 1u, 3000u, 5u, flag);
    st.firmware_started = flag;
    flush_range(ring, config.va, config.bytes);
    flush_range(ring, aux.va, aux.bytes);

    st.conn_fw_state = get32(conn, fw::kConnFwState);
    st.conn_os_state = get32(conn, fw::kConnOsState);
    st.pow_state = get32(aux_va + fw::kAuxSysData, fw::kSysDataPowState);
    st.mips_irq_status = mmio.rd32(fw::kRegMipsIrqStatus);
    st.mips_exception_status = mmio.rd32(fw::kRegMipsExceptionStatus);
    st.mips_unmapped_status = mmio.rd32(fw::kRegMipsRemapUnmappedStatus);
    st.firmware_timestamp = get32(sysinit, fw::kSysInitFirmwareStartedTimestamp);

    if (!started) {
        // The bootloader records its progress and exception state in the
        // MIPS_BOOT_DATA page, and the NMI handler copies MIPS state into
        // SYSINIT.  Clean/invalidate before reading those CPU-written pages.
        flush_range(ring, data.va + boot_data_off, fw::kBlockSize);
        flush_range(ring, sysinit, fw::kMipsStateSize);
        st.boot_stage = get32(data.va, boot_data_off + fw::kBootStageOffset);
        st.fw_error_state = get32(data.va, boot_data_off + fw::kBootErrStateOffset);
        st.fw_error_epc = get32(sysinit, fw::kSysInitMipsState + fw::kMipsStateErrorEpc);
        st.fw_sync = get32(sysinit, fw::kSysInitMipsState + fw::kMipsStateSync);
        st.fw_cause = get32(sysinit, fw::kSysInitMipsState + fw::kMipsStateCause);
        st.comp_updated = get32(osinit, comp + fw::kCompUpdated);
        st.phase = BootPhase::kBootTimeout;
        usr::KlogLine(ring).s("[pvr-rogue] firmware boot timeout")
            .s(" stage=").u(st.boot_stage)
            .s(" errstate=0x").x(st.fw_error_state)
            .s(" errpc=0x").x(st.fw_error_epc)
            .s(" cause=0x").x(st.fw_cause)
            .s(" sync=0x").x(st.fw_sync)
            .s(" irq=0x").x(st.mips_irq_status)
            .s(" exc=0x").x(st.mips_exception_status)
            .s(" unmapped=0x").x(st.mips_unmapped_status)
            .s(" fw=0x").x(st.conn_fw_state)
            .s(" os=0x").x(st.conn_os_state)
            .s(" comp=").u(st.comp_updated);
        return;
    }

    // Firmware wrote its compatibility block while starting.  It may set
    // bFirmwareStarted slightly before bUpdated; give it a short grace period.
    uint32_t updated = 0;
    if (!wait_sysinit_flag(ring, osinit, comp + fw::kCompUpdated, 1u, 500u, 5u, updated)) {
        (void)flush_range(ring, osinit + comp, fw::kCompSize);
        updated = get32(osinit, comp + fw::kCompUpdated);
    }
    flush_range(ring, osinit + comp, fw::kCompSize);
    st.comp_updated = updated;
    st.fw_processor_version = get32(osinit, comp + fw::kCompFwProcVer);
    st.ddk_version = get32(osinit, comp + fw::kCompDdkVer);
    st.ddk_build = get32(osinit, comp + fw::kCompDdkBuild);
    st.build_options = get32(osinit, comp + fw::kCompBuildOpts);
    st.comp_hw_bvnc_lo = get32(osinit, comp + fw::kCompHwBvnc + fw::kCompBvncValue);
    st.comp_hw_bvnc_hi = get32(osinit, comp + fw::kCompHwBvnc + fw::kCompBvncValue + 4u);
    st.comp_fw_bvnc_lo = get32(osinit, comp + fw::kCompFwBvnc + fw::kCompBvncValue);
    st.comp_fw_bvnc_hi = get32(osinit, comp + fw::kCompFwBvnc + fw::kCompBvncValue + 4u);

    // Complete the OS side of the connection handshake used by the native
    // driver: firmware is already ACTIVE, so announce OS ACTIVE.
    put32(conn, fw::kConnOsState, fw::kConnOsActive);
    (void)flush_range(ring, conn, fw::kConnSize);
    uint32_t os_elapsed = 0;
    uint32_t fw_state_now = 0;
    for (;;) {
        (void)flush_range(ring, conn, fw::kConnSize);
        fw_state_now = volatile_get32(conn, fw::kConnFwState);
        if ((fw_state_now == fw::kConnFwActive &&
             volatile_get32(conn, fw::kConnOsState) == fw::kConnOsActive) || os_elapsed >= 100u) break;
        usr::sleep_ms(ring, 1u);
        ++os_elapsed;
    }
    st.conn_fw_state = fw_state_now;
    st.conn_os_state = volatile_get32(conn, fw::kConnOsState);
    usr::KlogLine(ring).s("[pvr-rogue] os connect")
        .s(" fw=").u(st.conn_fw_state)
        .s(" os=").u(st.conn_os_state)
        .s(" ms=").u(os_elapsed);

    st.phase = BootPhase::kBooted;

    usr::KlogLine(ring).s("[pvr-rogue] firmware boot ok")
        .s(" ts=").x(st.firmware_timestamp)
        .s(" comp=").u(st.comp_updated)
        .s(" fwproc=0x").x(st.fw_processor_version)
        .s(" ddk=0x").x(st.ddk_version)
        .s(" build=").u(st.ddk_build)
        .s(" hw_bvnc=0x").x(st.comp_hw_bvnc_hi).x(st.comp_hw_bvnc_lo)
        .s(" fw_bvnc=0x").x(st.comp_fw_bvnc_hi).x(st.comp_fw_bvnc_lo)
        .s(" pow=").u(st.pow_state)
        .s(" fw_state=").u(st.conn_fw_state)
        .s(" os_state=").u(st.conn_os_state)
        .s(" irq=").u(irq);
    g_ram.booted = true;
    runtime_health_check(ring, st);
    runtime_phase2(ring, st);
    runtime_phase3(ring, st);
    runtime_phase4(ring, st);
    runtime_phase5(ring, st);
    fill_rogue_device();
    runtime_selftest(ring);
}

const RogueDevice* rogue_device() { return g_dev_valid ? &g_dev : nullptr; }

bool rogue_kccb_submit(abi::IoRing& ring, const uint8_t* cmd, uint32_t len,
                       uint32_t timeout_ms, uint32_t* slot, uint32_t* rtn) {
    const KccbResult res = kccb_submit(ring, cmd, len, timeout_ms);
    if (slot) *slot = res.slot;
    if (rtn) *rtn = res.rtn;
    return res.ok;
}

void rogue_fwccb_drain(abi::IoRing& ring) { fwccb_drain(ring); }

uint32_t rogue_reset_count() { return g_ram.fw_reset_count; }
uint32_t boot_fw_data32(uint32_t mips_va) {
    if (!g_ram.data.va || mips_va < 0xc0032000u) return 0u;
    const uint32_t off = mips_va - 0xc0032000u;
    if (off + 4u > g_ram.data.bytes) return 0u;
    return get32(g_ram.data.va, off);
}
bool runtime_self_test_passed() { return g_runtime_ok && g_dev_valid; }

} // namespace pvr::rogue
