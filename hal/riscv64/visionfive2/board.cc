// StarFive VisionFive 2 (JH7110): the device tree describes all that is in use so far
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "../common/platform.h"
#include "../../common/cmdline.h"
#include "../../common/percpu.h"

extern "C" {
extern const uint8_t g_boot_logo_start[];
extern const uint8_t g_boot_logo_end[];
}

namespace {

constexpr uint64_t kJh7110TimerHz = 4'000'000;
constexpr uintptr_t kSysconPcie0 = 0x10240000ULL;

hal::PlatformDevice g_vf2_platform_devices[1]{};
uint32_t g_vf2_platform_device_count = 0;

uint64_t vf2_timer_now() {
    uint64_t t;
    asm volatile("rdtime %0" : "=r"(t));
    return t;
}

void vf2_delay_ms(uint32_t ms) {
    const uint64_t deadline = vf2_timer_now() + kJh7110TimerHz * ms / 1000u;
    while (static_cast<int64_t>(deadline - vf2_timer_now()) > 0) {}
}

// Write back the SiFive JH7110 L2 cache lines covering [start, start+bytes) so the
// DC8200 scanout engine sees what the CPU wrote to the framebuffer.
void vf2_flush_l2(uintptr_t start, size_t bytes) {
    volatile uint64_t* flush64 = reinterpret_cast<volatile uint64_t*>(riscv::phys_ptr(0x2010000ULL + 0x200u));
    const uintptr_t end = start + bytes;
    if (bytes == 0) return;
    asm volatile("fence iorw, iorw" ::: "memory");
    for (uintptr_t line = start & ~uintptr_t{63}; line < end; line += 64) {
        *flush64 = line;
        // Each FLUSH64 command must complete before the next is written.
        asm volatile("fence iorw, iorw" ::: "memory");
    }
}

void vf2_cache_clean(hal::PhysAddr pa, size_t bytes) {
    // U74's L1 D-cache is write-back and the ccache FLUSH64 command only
    // writes back the shared L2. Sweep a scratch buffer larger than L1 so
    // dirty framebuffer lines are evicted into L2 first, then clean L2.
    static volatile uint8_t l1_evict[64u * 1024u];
    for (size_t i = 0; i < sizeof(l1_evict); i += 64) {
        l1_evict[i] = static_cast<uint8_t>(l1_evict[i] + 1u);
    }
    vf2_flush_l2(static_cast<uintptr_t>(pa), bytes);
}

void vf2_draw_boot_logo(hal::PhysAddr fb_phys, uint32_t width, uint32_t height, uint32_t pitch) {
    if (fb_phys == 0 || width < 2 || height < 2 || pitch < width * 4u) return;
    const uint8_t* p = g_boot_logo_start;
    const size_t len = static_cast<size_t>(g_boot_logo_end - g_boot_logo_start);
    if (len < 12) return;
    auto rd32 = [](const uint8_t* q) -> uint32_t {
        return uint32_t(q[0]) | (uint32_t(q[1]) << 8) | (uint32_t(q[2]) << 16) | (uint32_t(q[3]) << 24);
    };
    if (rd32(p) != 0x4F474F4Cu) return;
    const uint32_t lw = rd32(p + 4), lh = rd32(p + 8);
    if (lw == 0 || lh == 0 || lw > width || lh > height) return;

    uint32_t* fb = reinterpret_cast<uint32_t*>(riscv::phys_ptr(static_cast<uintptr_t>(fb_phys)));
    const uint32_t pitch_px = pitch / 4u;
    for (uint32_t y = 0; y < height; ++y) {
        uint32_t* row = fb + static_cast<size_t>(y) * pitch_px;
        for (uint32_t x = 0; x < width; ++x) row[x] = 0x00FFFFFFu;
    }

    const uint32_t ox = (width - lw) / 2u, oy = (height - lh) / 2u;
    size_t off = 12;
    uint32_t cx = 0, cy = 0;
    uint64_t left = static_cast<uint64_t>(lw) * lh;
    while (left != 0 && off + 8 <= len) {
        const uint32_t px = rd32(p + off), runs = rd32(p + off + 4);
        off += 8;
        uint32_t rem = runs > left ? static_cast<uint32_t>(left) : runs;
        if (rem == 0) break;
        left -= rem;
        while (rem != 0) {
            uint32_t take = lw - cx;
            if (take > rem) take = rem;
            uint32_t* dst = fb + static_cast<size_t>(oy + cy) * pitch_px + ox + cx;
            for (uint32_t i = 0; i < take; ++i) dst[i] = px;
            cx += take;
            if (cx == lw) {
                cx = 0;
                ++cy;
            }
            rem -= take;
        }
    }
    vf2_flush_l2(static_cast<uintptr_t>(fb_phys), static_cast<size_t>(pitch) * height);
}

// U-Boot leaves the DC8200/HDMI scanout on at 1920x1080.  Reconfigure the DC pixel
// clock divider (PLL2/11 = 108 MHz), the INNO HDMI TX PLL and both blocks' timing
// registers for native 1280x1024@60 (VESA DMT).  Returns true if changed.
bool vf2_set_display_1280x1024() {
    volatile uint32_t* dc = reinterpret_cast<volatile uint32_t*>(riscv::phys_ptr(0x29400000ULL));
    volatile uint32_t* hdmi = reinterpret_cast<volatile uint32_t*>(riscv::phys_ptr(0x29590000ULL));
    volatile uint32_t* vout = reinterpret_cast<volatile uint32_t*>(riscv::phys_ptr(0x295c0000ULL));
    if (dc[0x1400 / 4] < 0x40000000u || (dc[0x1400 / 4] & 0xFFFu) != 0 ||
        dc[0x1408 / 4] != 1920u * 4u) {
        return false;
    }

    dc[0x1ccc / 4] = 0; // stop scanout while reclocking

    // VOUTCRG clock index 1 (DC8200_PIX): divider 11 of PLL2 1188 MHz = 108 MHz.
    vout[1] = (vout[1] & ~0x3Fu) | 11u;

    auto hr = [&](uint32_t off) -> uint32_t { return hdmi[off]; };

    // INNO HDMI TX PLL: 108000000 Hz (StarFive pre/post divider table entry).
    hdmi[0x63] = 0; // PHY power down
    hdmi[0x1a0] = 0x01;
    hdmi[0x1aa] = 0x0f;
    hdmi[0x1a1] = 0x01;
    hdmi[0x1a2] = 0xf0;
    hdmi[0x1a3] = 0x5a;
    hdmi[0x1a4] = 0x30;
    hdmi[0x1a5] = 0x05;
    hdmi[0x1a6] = 0x42;
    hdmi[0x1ab] = 0x01;
    hdmi[0x1ac] = 0x14;
    hdmi[0x1ad] = 0x01;
    hdmi[0x1aa] = 0x0e;
    hdmi[0x1a0] = 0x00;

    const uint64_t lock_deadline = vf2_timer_now() + kJh7110TimerHz / 10u;
    while (!(hr(0x1a9) & 1u) && static_cast<int64_t>(lock_deadline - vf2_timer_now()) > 0) {}
    while (!(hr(0x1af) & 1u) && static_cast<int64_t>(lock_deadline - vf2_timer_now()) > 0) {}

    // External DE, RGB888 input.
    hdmi[0x01] = 0x01;
    hdmi[0x02] = 0x30;
    hdmi[0x03] = 0x01;
    hdmi[0x04] = 0x18;

    // HDMI external timing: 1280x1024@60, +H/+V sync.
    hdmi[0x08] = 0x0d; // external video, positive H/V sync
    hdmi[0x09] = 0x98; hdmi[0x0a] = 0x06; // htotal 1688
    hdmi[0x0b] = 0x98; hdmi[0x0c] = 0x01; // hblank 408
    hdmi[0x0d] = 0x68; hdmi[0x0e] = 0x01; // hdelay 360
    hdmi[0x0f] = 0x70; hdmi[0x10] = 0x00; // hduration 112
    hdmi[0x11] = 0x2a; hdmi[0x12] = 0x04; // vtotal 1066
    hdmi[0x13] = 0x2a; // vblank 42
    hdmi[0x14] = 0x29; // vdelay 41
    hdmi[0x15] = 0x03; // vduration 3

    // AVI InfoFrame: RGB, underscan, 4:3 picture, no CEA VIC (VIC=0).
    static constexpr uint8_t kAvi[17] = {
        0x82, 0x02, 0x0d, 0x55, 0x12, 0x08, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    };
    hdmi[0x9f] = 0x06; // INFOFRAME_AVI
    for (uint32_t i = 0; i < sizeof(kAvi); ++i) hdmi[0xa0 + i] = kAvi[i];
    hdmi[0xc9] = 0x10; // normal video mode

    hdmi[0x61] = 0x00; // PHY power on
    hdmi[0x1b2] = 0x8f; // TMDS driver on
    vf2_delay_ms(50);
    hdmi[0xce] = 0x00;
    hdmi[0xce] = 0x01;

    // DC8200 timing: 1280x1024@60, +H/+V sync, 32 bpp stride 5120.
    dc[0x1430 / 4] = 0x06980500u; // htotal 1688, hactive 1280
    dc[0x1438 / 4] = 0x42d00530u; // hsync 1328..1440, positive
    dc[0x1440 / 4] = 0x042a0400u; // vtotal 1066, vactive 1024
    dc[0x1448 / 4] = 0x42020401u; // vsync 1025..1028, positive
    dc[0x1408 / 4] = 1280u * 4u;
    dc[0x1810 / 4] = 0x02000500u; // plane size 1280x1024
    dc[0x24e0 / 4] = 0x02000500u; // plane bottom-right 1280x1024

    dc[0x1ccc / 4] = 1; // start scanout
    vf2_delay_ms(100);
    return true;
}

void vf2_node(const hal::fdt::Node& n, riscv::Platform& hw) {
    if (!n.has_compatible("starfive,jh7110-pcie")) return;
    uint64_t addr = 0, size = 0;
    // pcie0 (VL805 USB 3.0 xHCI) has its ECAM at 0x9_40000000; pcie1 is not used.
    // U-Boot `pci enum` initializes the host, PHY, clocks and ATRs before `go`.
    // Only touch the ECAM when the data link is already up: a read through an
    // uninitialized PLDA ATR can stall the AXI bus forever.
    const uint32_t link = *reinterpret_cast<volatile uint32_t*>(riscv::phys_ptr(kSysconPcie0 + 0x1b8u));
    if (n.get_reg(0, addr, size) && addr == 0x940000000ULL && size >= (2ULL << 20) && (link & (1u << 5)) != 0) {
        hw.ecam_base = static_cast<uintptr_t>(addr);
        const uint64_t buses = size >> 20;
        hw.ecam_buses = buses < 256u ? static_cast<uint32_t>(buses) : 256u;
    }
}

bool vf2_gpu_probe() {
    constexpr uintptr_t kSyscrg = 0x13020000ULL;
    constexpr uintptr_t kPmu = 0x17030000ULL;
    volatile uint32_t* syscrg = reinterpret_cast<volatile uint32_t*>(riscv::phys_ptr(kSyscrg));
    volatile uint32_t* pmu = reinterpret_cast<volatile uint32_t*>(riscv::phys_ptr(kPmu));
    // Clock gates in enable order: NOC_BUS_GPU_AXI, GPU_APB, GPU_RTC_TOGGLE,
    // GPU_CORE_CLK, GPU_SYS_CLK. Only bit 31 is touched; muxes and dividers stay.
    constexpr uint32_t kClockOffsets[5] = {0xC8u, 0xC0u, 0xC4u, 0xB8u, 0xBCu};
    constexpr uint32_t kResetAssert = 0x2F8u;
    constexpr uint32_t kResetStatus = 0x308u;
    constexpr uint32_t kResetBits = (1u << 21) | (1u << 22);
    constexpr uint32_t kGpuAPower = 1u << 2;

    // Snapshot everything before any write so a failed probe can roll back.
    uint32_t clocks[5];
    for (uint32_t i = 0; i < 5; ++i) clocks[i] = syscrg[kClockOffsets[i] / 4u];
    const uint32_t reset_prior = syscrg[kResetAssert / 4u];
    const bool pmu_was_on = (pmu[0x80u / 4u] & kGpuAPower) != 0;

    bool ok = true;
    if (!pmu_was_on) {
        pmu[0x0Cu / 4u] = kGpuAPower;
        pmu[0x44u / 4u] = 0xFFu;
        pmu[0x44u / 4u] = 0x05u;
        pmu[0x44u / 4u] = 0x50u;
        asm volatile("fence iorw, iorw" ::: "memory");
        const uint64_t deadline = vf2_timer_now() + kJh7110TimerHz / 10u;
        while ((pmu[0x80u / 4u] & kGpuAPower) == 0 &&
               static_cast<int64_t>(deadline - vf2_timer_now()) > 0) {}
        if ((pmu[0x80u / 4u] & kGpuAPower) == 0) ok = false;
    }

    if (ok) {
        for (uint32_t i = 0; i < 5; ++i) {
            const uint32_t index = kClockOffsets[i] / 4u;
            syscrg[index] = syscrg[index] | 0x80000000u;
        }
        asm volatile("fence iorw, iorw" ::: "memory");

        // Deassert APB/DOMA together in one read-modify-write.  As in the
        // JH7110 reset driver, the status bits are set once the resets are
        // released (opposite polarity to the assert register).
        syscrg[kResetAssert / 4u] = syscrg[kResetAssert / 4u] & ~kResetBits;
        const uint64_t deadline = vf2_timer_now() + kJh7110TimerHz / 10u;
        while ((syscrg[kResetStatus / 4u] & kResetBits) != kResetBits &&
               static_cast<int64_t>(deadline - vf2_timer_now()) > 0) {}
        if ((syscrg[kResetStatus / 4u] & kResetBits) != kResetBits) ok = false;
    }

    if (!ok) {
        syscrg[kResetAssert / 4u] = reset_prior;
        for (uint32_t i = 0; i < 5; ++i) syscrg[kClockOffsets[i] / 4u] = clocks[i];
        if (!pmu_was_on) {
            pmu[0x10u / 4u] = kGpuAPower;
            pmu[0x44u / 4u] = 0xFFu;
            pmu[0x44u / 4u] = 0x0Au;
            pmu[0x44u / 4u] = 0xA0u;
            asm volatile("fence iorw, iorw" ::: "memory");
            const uint64_t deadline = vf2_timer_now() + kJh7110TimerHz / 10u;
            while ((pmu[0x80u / 4u] & kGpuAPower) != 0 &&
                   static_cast<int64_t>(deadline - vf2_timer_now()) > 0) {}
        }
    }
    asm volatile("fence iorw, iorw" ::: "memory");
    return ok;
}

void vf2_devices(hal::BootInfo& boot) {
    boot.net_mmio_phys = 0x16030000ULL; // GMAC0
    boot.net_irq = 7;                   // GMAC0 macirq
    boot.net_mmio_len = 0x10000;
    boot.net_kind = abi::kNetKindStarFiveGmac;
    boot.blk_mmio_phys = 0x16020000ULL; // SDIO1 (microSD)
    boot.blk_irq = 75;                  // SDIO1 IRQ
    boot.blk_mmio_len = 0x10000;
    boot.blk_kind = abi::kBlkKindStarFiveMmc;

    const char* const cmdline = boot.cmdline;
    if (cmdline && (hal::cmdline_has(cmdline, "vf2.gpu=1") || hal::cmdline_has(cmdline, "vf2.gpu"))) {
        if (vf2_gpu_probe()) {
            g_vf2_platform_devices[0] = {};
            g_vf2_platform_devices[0].phys = 0x18000000ULL;
            g_vf2_platform_devices[0].size = 0x100000u;
            g_vf2_platform_devices[0].irq = 82;
            g_vf2_platform_devices[0].kind = abi::kPlatformPvrRogue;
            g_vf2_platform_devices[0].clock_khz = 0;
            g_vf2_platform_device_count = 1;
            boot.platform_devices = g_vf2_platform_devices;
            boot.platform_device_count = g_vf2_platform_device_count;
        }
    }
}

// The JH7110 BootROM does not power-cycle the microSD card on a warm reset and
// fails to re-read the SPL (dwmci_s: Response Timeout) if the kernel leaves the
// card in 4-bit transfer mode.  Put the card back into its idle 1-bit state at
// the 400 kHz identification clock and reset the SDIO1 controller before
// triggering the watchdog.
void vf2_sdio_idle() {
    volatile uint32_t* const sdio =
        reinterpret_cast<volatile uint32_t*>(riscv::phys_ptr(0x16020000ULL));
    constexpr uint32_t kCtrl = 0x000u, kPwren = 0x004u, kClkdiv = 0x008u,
                       kClksrc = 0x00cu, kClkena = 0x010u, kCtype = 0x018u,
                       kCmdarg = 0x028u, kCmd = 0x02cu, kRintsts = 0x044u,
                       kStatus = 0x048u, kUhsReg = 0x074u;
    constexpr uint32_t kCtrlResetAll = 1u | 2u | 4u; // controller, FIFO, DMA
    constexpr uint32_t kCmdStart = 1u << 31u, kCmdUseHold = 1u << 29u,
                       kCmdUpdClk = 1u << 21u, kCmdSendInit = 1u << 15u,
                       kCmdPrvDatWait = 1u << 13u;
    constexpr uint32_t kRintCdone = 1u << 2u;
    constexpr uint32_t kCmdErr = (1u << 8u) | (1u << 6u) | (1u << 1u); // RTO, RCRC, RE
    constexpr uint32_t kStatusBusy = 1u << 9u;
    constexpr uint32_t kClkenEnable = 1u, kClkenLowPwr = 1u << 16u;

    auto wait_clear = [&](uint32_t off, uint32_t mask, uint32_t ms) {
        const uint64_t end = vf2_timer_now() + kJh7110TimerHz * ms / 1000u;
        while ((sdio[off / 4u] & mask) != 0u &&
               static_cast<int64_t>(end - vf2_timer_now()) > 0) {}
    };
    auto update_clock = [&] {
        sdio[kCmd / 4u] = kCmdPrvDatWait | kCmdUpdClk | kCmdStart;
        wait_clear(kCmd, kCmdStart, 5u);
    };

    wait_clear(kStatus, kStatusBusy, 5u); // let a previous transfer finish
    sdio[kClkena / 4u] = 0u;
    sdio[kCtrl / 4u] = kCtrlResetAll;
    wait_clear(kCtrl, kCtrlResetAll, 10u);

    sdio[kPwren / 4u] = 1u;
    sdio[kClksrc / 4u] = 0u;
    sdio[kClkdiv / 4u] = 63u; // 50 MHz / (2 * 64) = 390 kHz identification clock
    update_clock();
    sdio[kClkena / 4u] = kClkenEnable | kClkenLowPwr;
    update_clock();

    sdio[kCtype / 4u] = 0u; // 1-bit bus
    sdio[kUhsReg / 4u] = 0u;
    vf2_delay_ms(2u); // like the block driver, let the card see a stable clock
    sdio[kCmdarg / 4u] = 0u;
    sdio[kRintsts / 4u] = 0xffffffffu;
    // CMD0 (GO_IDLE_STATE) with SEND_INIT supplies the 80 initialization clocks
    // and resets the card from 4-bit transfer to its idle 1-bit state.
    sdio[kCmd / 4u] = kCmdStart | kCmdUseHold | kCmdPrvDatWait | kCmdSendInit;
    const uint64_t end = vf2_timer_now() + kJh7110TimerHz / 20u; // 50 ms
    while ((sdio[kRintsts / 4u] & (kRintCdone | kCmdErr)) == 0u &&
           static_cast<int64_t>(end - vf2_timer_now()) > 0) {}
    sdio[kRintsts / 4u] = 0xffffffffu;

    sdio[kClkena / 4u] = 0u;
    sdio[kCtrl / 4u] = kCtrlResetAll;
    wait_clear(kCtrl, kCtrlResetAll, 10u);
    asm volatile("fence iorw, iorw" ::: "memory");
}

void vf2_reboot() {
    // OpenSBI's JH7110 cold reboot writes both the AXP15060 power-off and reset
    // bits, which powers the board off instead. Use the JH7110 watchdog reset.
    vf2_sdio_idle();
    volatile uint32_t* syscrg = reinterpret_cast<volatile uint32_t*>(riscv::phys_ptr(0x13020000ULL));
    volatile uint32_t* wdt = reinterpret_cast<volatile uint32_t*>(riscv::phys_ptr(0x13070000ULL));
    syscrg[122] = syscrg[122] | 0x80000000u; // WDT APB clock gate
    syscrg[123] = syscrg[123] | 0x80000000u; // WDT core clock gate
    constexpr uint32_t kRstMask = (1u << 13) | (1u << 14); // WDT APB/CORE resets (group 3)
    syscrg[0x304 / 4] &= ~kRstMask;
    for (uint32_t i = 0; i < 100000u && (syscrg[0x314 / 4] & kRstMask) != 0; ++i) {}
    wdt[0xc00 / 4] = 0x1acce551u; // unlock
    wdt[0x008 / 4] = 0x2u;        // reset enable
    wdt[0x000 / 4] = 0x10000u;    // load count
    wdt[0x00c / 4] = 1u;          // clear interrupt / reload
    wdt[0x008 / 4] = 0x3u;        // enable counter + reset
    for (;;) asm volatile("" ::: "memory");
}

bool vf2_pci_addr_valid(uint8_t bus, uint8_t slot) {
    // pcie0's ECAM maps the root complex bus (0, root port at dev 0) and the link
    // partner's bus (1, dev 0 only). PLDA config reads to absent slots never complete.
    return (bus == 0 || bus == 1) ? slot == 0 : true;
}

bool vf2_framebuffer(hal::MemMap& mem, riscv::BootFb& fb) {
    const bool changed = vf2_set_display_1280x1024();
    if (changed) fb.reconfigured = true;
    volatile uint32_t* dc = reinterpret_cast<volatile uint32_t*>(riscv::phys_ptr(0x29400000ULL));
    const uint32_t base = dc[0x1400 / 4];
    const uint32_t stride = dc[0x1408 / 4];
    if (base >= 0x40000000u && (base & 0xFFFu) == 0 && stride == 1280u * 4u) {
        fb.phys = base;
        // JH7110 maps RAM uncached at physical + 0x4_00000000; use it for
        // CPU framebuffer mappings so scanout sees writes without flush races.
        fb.uncached_phys = fb.phys + 0x400000000ULL;
        fb.width = 1280;
        fb.height = 1024;
        fb.pitch = stride;
        fb.bpp = 32;
        mem.reserve(fb.phys, 1920ULL * 1080u * 4u);
        vf2_draw_boot_logo(fb.phys, fb.width, fb.height, fb.pitch);
    }
    if (changed) fb.note = "[kern] vf2: HDMI 1280x1024@60 (108 MHz)\n";
    return fb.phys != 0;
}

} // namespace

// U-Boot may leave the device tree anywhere in RAM, so all of it is mapped.
constinit const riscv::Board riscv::kBoard{
    .name = "visionfive2",
    .firmware_size = 0,
    .defaults = {.ram_base = 0x40000000, .ram_end = 0, .timer_hz = 4'000'000,
                 .uart = {.base = 0x10000000, .irq = 32, .shift = 2, .width = 4},
                 .plic_base = 0x0c000000, .plic_irqs = 136, .plic_context = 2, .ecam_base = 0, .ecam_buses = 0},
    .node = vf2_node,
    .devices = vf2_devices,
    .rtc_secs = nullptr,
    .framebuffer = vf2_framebuffer,
    .cache_clean = vf2_cache_clean,
    .pci_addr_valid = vf2_pci_addr_valid,
    .reboot = vf2_reboot,
    .hide_pci_rc_bars = true,
    .uncached_dram_offset = 0x400000000ULL,
};
