// STMicro KYRO / KYRO II (STG4000 / STG4500, PowerVR Series 3, 104a:0010): probe, core clock and SDRAM, video memory, 3D hooks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/powervr-kyro/kyro_internal.h"

#include "common/klog.h"
#include "common/pci_client.h"

namespace fb::kyro {

KyroDev g_kyro;

namespace {

void log(KyroDev* d, const char* a, uint32_t v = ~0u, const char* b = nullptr) {
    if (!d->ring) return;
    usr::KlogLine l(*d->ring);
    l.s("[kyro] ").s(a);
    if (v != ~0u) l.u(v);
    if (b) l.s(b);
}

void core_pll(KyroDev* d, uint16_t pll) {
    const uint16_t lo = kCorePllLo | (pll & 0xffu), hi = kCorePllHi | (pll >> 8);
    // a pause after each word: without it the clock does not reliably set (STG4000InitDevice.c:288-291)
    cfg_w16(d->ring, d->bdf, kCfgCorePll, lo), delay_us(d->ring, 1000);
    cfg_w16(d->ring, d->bdf, kCfgCorePll, lo | kCorePllStrobe), delay_us(d->ring, 1000);
    cfg_w16(d->ring, d->bdf, kCfgCorePll, hi), delay_us(d->ring, 1000);
    cfg_w16(d->ring, d->bdf, kCfgCorePll, hi | kCorePllStrobe), delay_us(d->ring, 1000);
}

// SDRAMPowerStat bit 0 follows the SDRAM clock, 250 ms at most (kyro_legacy.c)
bool wait_sdram_clock(KyroDev* d, bool running) {
    const uint64_t end = now_us(d->ring) + 250000;
    for (uint32_t polls = 0;; ++polls) {
        if (((rd(d, kSdramPower) & 1u) != 0) == running) return true;
        if (!d->ring ? polls > 1000 : now_us(d->ring) > end) return false;
        delay_us(d->ring, 10);
    }
}

// PMX2ProgramCorePLL: the SDRAM clock stops around the PLL change; on any failure the 100 MHz state comes back
// (kyro_legacy.c kyro_pmx2_vendor_clock)
bool clock_175(KyroDev* d) {
    const uint32_t conf2 = rd(d, kSdramConf2), refresh = rd(d, kSdramRefresh);
    if ((rd(d, kThread0) | rd(d, kThread1)) & 1u) return false;
    if ((conf2 & kSdramClockStop) || !(rd(d, kSdramPower) & 1u)) return false;
    wr(d, kSdramConf2, conf2 | kSdramClockStop);
    if (wait_sdram_clock(d, false)) {
        core_pll(d, kCorePll175);
        wr(d, kSdramConf2, conf2);
        if (wait_sdram_clock(d, true)) {
            wr(d, kSdramRefresh, kRefresh175);
            return true;
        }
        wr(d, kSdramConf2, conf2 | kSdramClockStop);
        (void)wait_sdram_clock(d, false);
        core_pll(d, kCorePll100);
        wr(d, kSdramRefresh, refresh);
    }
    wr(d, kSdramConf2, conf2);
    (void)wait_sdram_clock(d, true);
    return false;
}

struct MemState {
    uint32_t arb, conf0, conf1, conf2, refresh;
    bool operator==(const MemState&) const = default;
};
MemState mem_read(KyroDev* d) { return {rd(d, kSdramArb), rd(d, kSdramConf0), rd(d, kSdramConf1), rd(d, kSdramConf2), rd(d, kSdramRefresh)}; }
void mem_write(KyroDev* d, const MemState& m) {
    wr(d, kSdramArb, m.arb), wr(d, kSdramConf0, m.conf0), wr(d, kSdramConf1, m.conf1), wr(d, kSdramConf2, m.conf2), wr(d, kSdramRefresh, m.refresh);
}

// The five SDRAM words NP1BHardReset replays on the board with subsystem 1681:c010, before its 175 MHz; on failure the
// state of SetCoreClockPLL at 100 MHz with the clock stopped until all words are back (kyro_legacy.c, vendor memory clock)
bool clock_175_vbios(KyroDev* d) {
    static constexpr MemState kVbios = {0x0080, 0x49a5, 0x8732, 0x0031, 0x0020}; // kyro_legacy.c kyro_pmx2_vbios_memory
    const MemState saved = mem_read(d);
    if ((rd(d, kThread0) | rd(d, kThread1)) & 1u) return false;
    if ((saved.conf2 & kSdramClockStop) || !(rd(d, kSdramPower) & 1u)) return false;
    mem_write(d, kVbios);
    if (!(mem_read(d) == kVbios)) return mem_write(d, saved), false;
    MemState want = kVbios;
    want.refresh = kRefresh175;
    if (clock_175(d) && mem_read(d) == want && (rd(d, kSdramPower) & 1u)) return true;
    wr(d, kSdramConf2, rd(d, kSdramConf2) | kSdramClockStop);
    if (!wait_sdram_clock(d, false)) return log(d, "SDRAM clock does not stop for the 100 MHz rollback"), false;
    core_pll(d, kCorePll100);
    wr(d, kSdramArb, saved.arb), wr(d, kSdramConf0, saved.conf0), wr(d, kSdramConf1, saved.conf1), wr(d, kSdramRefresh, saved.refresh);
    wr(d, kSdramConf2, saved.conf2);
    if (!wait_sdram_clock(d, true) || !(mem_read(d) == saved)) log(d, "SDRAM rollback to 100 MHz failed");
    return false;
}

void status(FbDev* self, gpu::Vec<char>& out) {
    const KyroDev* d = dev_of(self);
    auto num = [&](const char* key, uint64_t v) {
        char s[24];
        int n = 0;
        do s[n++] = static_cast<char>('0' + v % 10), v /= 10;
        while (v);
        out.append(" ", 1), out.append(key, __builtin_strlen(key)), out.append("=", 1);
        while (n) out.append(&s[--n], 1);
    };
    num("vram_mb", d->vram >> 20), num("core_mhz", d->core_175 ? 175 : 100), num("pixel_khz", d->disp.pll_khz);
    num("dvi", d->disp.out == Output::kDvi), num("dpms", d->disp.dpms), num("modesets", d->modesets), num("flips", d->flips);
    const RenderStats& r = d->rstats;
    num("scenes", r.scenes), num("input_tris", r.input), num("tris", r.tris), num("items", r.items), num("full_scenes", r.full), num("waits", r.waits);
    num("ccb", d->uc.on), num("d2", d->uc.d2_on), num("d2_fills", d->uc.d2_fills), num("d2_blits", d->uc.d2_blits),
        num("timeouts", r.timeouts), num("clipped", r.clipped), num("upload_kib", r.upload_kib), num("dead", d->dead);
}

bool key_is(const char* key, size_t len, const char* want) { return len == __builtin_strlen(want) && !__builtin_memcmp(key, want, len); }

// set dpms 0..3; set dvi 0|1 when the encoder is there; set ccb 0|1: scenes through the PMX2 firmware
bool set(FbDev* self, const char* key, size_t len, uint32_t value) {
    KyroDev* d = dev_of(self);
    if (key_is(key, len, "dpms")) return set_dpms(d, value), true;
    if (key_is(key, len, "ccb")) { // scenes through the BG3D firmware, else started directly
        const char* why = nullptr;
        if (!value) return ucode_stop(d), true;
        if (d->uc.on) return true;
        if (!ucode_load(d, why)) return log(d, "PMX2 firmware not started: ", ~0u, why), false;
        return true;
    }
    if (key_is(key, len, "dvi")) {
        if (value && !d->ch7009) return false;
        d->disp.out = value ? Output::kDvi : Output::kCrt;
        return kyro_hw_set_mode(self, self->width, self->height, self->depth());
    }
    return false;
}

} // namespace

// SetCoreClockPLL order (STG4000InitDevice.c:241-310) with the core at 100 MHz, then 175 MHz on KYRO II as PMX2BootDevice
// selects it, then the ISP released before the DAC is set (notes §37, kyro_legacy.c kyro_hw_init)
bool core_init(KyroDev* d) {
    const uint32_t mem = (d->subsys & 0x70u) >> 4, speed = (d->subsys & 0x180u) >> 7;
    if (mem > 4 || speed > 2) return log(d, "unknown memory in subsystem id ", d->subsys), false;
    wr(d, kIntMask, 0xffff);
    wr(d, kThread0, rd(d, kThread0) & ~1u);
    wr(d, kThread1, rd(d, kThread1) & ~1u);
    for (uint32_t i = 0; i < 2; ++i) {
        wr(d, kSoftReset, kRstReg | kRstRom);
        wr(d, kSoftReset, kRstReg | kRstTa | kRstRom);
        if (!i) wr(d, kTaConfig, 0);
    }
    wr(d, kSdramArb, kSdramArbCfg[mem]);
    const bool k2 = d->rev >= kPciRevKyro2;
    wr(d, kSdramConf0, k2 ? kSdramConf0Kyro2 : kSdramConf0Kyro1);
    wr(d, kSdramConf1, k2 ? kSdramCfgKyro2[mem] : kSdramCfgKyro1[mem]);
    wr(d, kSdramConf2, kSdramConf2Value);
    wr(d, kSdramRefresh, kSdramRsh[speed]);
    core_pll(d, kCorePll100);
    wr(d, kSoftReset, kRstAll);
    d->core_175 = k2 && (d->subsys_vendor == kSubsysVbiosVendor && d->subsys == kSubsysVbiosDevice ? clock_175_vbios(d) : clock_175(d));
    if (k2 && !d->core_175) log(d, "175 MHz core clock failed, staying at 100 MHz");
    wr(d, kThread0, 0);
    wr(d, kThread1, 0);
    wr(d, kIntMask, 0xffff);
    wr(d, kSoftReset, 0xfffffb82u);
    delay_us(d->ring, 10);
    wr(d, kSoftReset, kRstAll);
    wr(d, kAlutWindow, 0); // host window selector of the ALUT
    (void)rd(d, kAlutWindow);
    // VGA registers reset once (STG4000VTG.c:17-36 DisableVGA)
    wr(d, kSoftReset, rd(d, kSoftReset) & ~kRstVga);
    delay_us(d->ring, 10);
    wr(d, kSoftReset, rd(d, kSoftReset) | kRstVga);
    return true;
}

// Sizes above 16 MiB where the word below the end does not alias half the size lower (kyro_drv.c kyro_detect_vram)
uint32_t vram_detect(KyroDev* d, uint32_t mapped) {
    static constexpr uint32_t kPattern[2] = {0x5a3cc3a5u, 0xa5c33c5au};
    volatile uint32_t* v = d->base.pixels;
    uint32_t found = kVramMin;
    for (uint64_t size = 2ull * kVramMin; size <= mapped && size <= kVramMax; size *= 2) {
        const uint32_t at = static_cast<uint32_t>(size - (1u << 20) + 0x40), low = at - static_cast<uint32_t>(size / 2);
        const uint32_t saved = v[at / 4], saved_low = v[low / 4];
        bool ok = true;
        for (uint32_t i = 0; i < 2 && ok; ++i) {
            v[at / 4] = kPattern[i];
            v[low / 4] = ~kPattern[i];
            ok = v[at / 4] == kPattern[i] && v[low / 4] == ~kPattern[i];
        }
        v[low / 4] = saved_low;
        v[at / 4] = saved;
        if (!ok) break;
        found = static_cast<uint32_t>(size);
    }
    return found;
}

// The driver's memory sits below 16 MiB, where the 21-bit cursor and scanout fields and the firmware reach it: the
// firmware's range at the top, the cursor slots below it; the heap is the screen's range below them and all memory
// above 16 MiB
bool attach(KyroDev* d) {
    FbDev& b = d->base;
    const uint32_t top = d->vram < kVramMin ? d->vram : kVramMin;
    if (top < kVramMin) return false;
    const uint32_t start = kUcodeBase - 2 * kCursorSlot;
    d->reserved = top - start;
    d->cursor_off = start;
    b.name = "powervr-kyro";
    b.hw_present = true, b.hw_cursor = true;
    b.vram_bytes = d->vram;
    b.vram_low_end = start;
    b.vram_heap_start = top;
    b.scanout_align = 4096;
    b.tex_pitch_align = 128; // rows the ISP background load can read
    b.depths = kDepth8 | kDepth15 | kDepth16 | kDepth24 | kDepth32;
    b.hw_set_mode = kyro_hw_set_mode, b.hw_set_scanout = kyro_hw_set_scanout;
    b.hw_cursor_set = kyro_cursor_set, b.hw_cursor_move = kyro_cursor_move;
    b.hw_fill_rect = kyro_hw_fill_rect, b.hw_blit_2d = kyro_hw_blit_2d;
    b.hw_fill_area = kyro_hw_fill_area, b.hw_copy_area = kyro_hw_copy_area;
    b.hw_status = status, b.hw_set = set;
    if (!display_init(d)) return false;
    init_pipe(d);
    return true;
}

} // namespace fb::kyro

namespace fb {
using namespace kyro;

FbDev* probe_powervr_kyro_pci(abi::IoRing& ring, const abi::PciDevInfo& p) {
    // BAR0 local memory, BAR1 the registers (kyro_drv.c probe)
    const uintptr_t fb_va = abi::pci_bar_va(p, 0), regs = abi::pci_bar_va(p, 1);
    if (!fb_va || !regs || p.bar[1].map_size < kRegsBytes || p.bar[0].map_size < kVramMin) return nullptr;
    KyroDev& d = g_kyro;
    d = KyroDev{};
    d.ring = &ring, d.regs = regs, d.rev = p.rev;
    d.bdf = abi::pci_encode_bdf(p.bus, p.slot, p.func);
    uint32_t subsys = 0;
    (void)usr::pci_cfg_read32(ring, d.bdf, abi::kPciRegSubsys, &subsys);
    d.subsys_vendor = static_cast<uint16_t>(subsys), d.subsys = static_cast<uint16_t>(subsys >> 16);
    d.base.pixels = reinterpret_cast<volatile uint32_t*>(fb_va);
    if (p.bar[0].addr >> 32 == 0 && p.bar[1].addr >> 32 == 0) // the firmware's device addresses are 32 bits
        d.uc.fb_phys = static_cast<uint32_t>(p.bar[0].addr), d.uc.reg_phys = static_cast<uint32_t>(p.bar[1].addr);
    if (!core_init(&d)) return nullptr;
    d.vram = vram_detect(&d, static_cast<uint32_t>(p.bar[0].map_size < kVramMax ? p.bar[0].map_size : kVramMax));
    usr::KlogLine(ring).s("[kyro] ").s(d.rev >= kPciRevKyro2 ? "KYRO II" : "KYRO").s(" rev ").u(d.rev).s(", ").u(d.vram >> 20).s(" MB, subsystem ")
        .x(d.subsys, 4);
    if (!attach(&d)) return nullptr;
    return &d.base;
}

} // namespace fb
