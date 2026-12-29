// Sharp X68030 (MC68030) HAL
// Ported from René Rebe's Linux m68k X68030 hardware definitions, MFP timer/IRQ, SCC, RTC, and power logic.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/platform.h"
#include "abi/ring.h"
#include "../common/mmu.h"
#include "../../common/boot_mods.h"
#include "../../common/rtc.h"

extern "C" {
extern char _kernel_end[];
int x68k_probe_byte_asm(uint32_t addr);
int x68k_probe_long_asm(uint32_t addr, uint32_t val);
[[noreturn]] void x68k_rom_reset_asm();
}

namespace {

// Sharp X68030 physical memory & 24-bit I/O space (from arch/m68k/include/asm/x68k.h)
constexpr uint32_t kX68kLowRamMax    = 0x00C00000u; // Up to 12 MiB main RAM
constexpr uint32_t kX68kHighRamBase  = 0x01000000u; // High memory expansion board (e.g. TS-6BE16)
constexpr uint32_t kX68kHighRamMax   = 0x01000000u; // Up to 16 MiB high RAM
constexpr uint32_t kX68kHighRamStep  = 0x00100000u; // 1 MiB probe step

constexpr uint32_t kX68kIoBase       = 0x00C00000u; // VRAM + devices + ROM
constexpr uint32_t kX68kIoSize       = 0x00400000u; // 0x00C00000..0x00FFFFFF

// Display & Video Controller
constexpr uint32_t kX68kGvramBase    = 0x00C00000u; // 512x512 16bpp GVRAM (512 KiB)
constexpr uint32_t kX68kGvramSize    = 0x00080000u;
constexpr uint32_t kX68kCrtcBase     = 0x00E80000u; // CRTC + Video Controller / Palette (0x00E80000..0x00E83FFF)
constexpr uint32_t kX68kCrtcSize     = 0x00004000u;

// On-board peripherals
constexpr uint32_t kX68kDmacBase     = 0x00E84000u; // Hitachi HD63450 4-ch DMAC
constexpr uint32_t kX68kMfpBase      = 0x00E88000u; // Motorola MC68901 MFP (odd bytes)
constexpr uint32_t kX68kRtcBase      = 0x00E8A000u; // Ricoh RP5C15/RP5C01 RTC (odd bytes)
constexpr uint32_t kX68kSysPortBase  = 0x00E8E000u; // System Port
constexpr uint32_t kX68kAdpcmCmd     = 0x00E92001u; // OKI MSM6258 ADPCM command
constexpr uint32_t kX68kSpcIntBase   = 0x00E96020u; // Internal Fujitsu MB89352 SPC SCSI
constexpr uint32_t kX68kSccBase      = 0x00E98000u; // Zilog Z85C30 SCC (odd bytes, stride 2)
constexpr uint32_t kX68kIocBase      = 0x00E9C000u; // I/O Controller (IOC)
constexpr uint32_t kX68kSpcExtBase   = 0x00EA0000u; // External CZ-6BS1 MB89352 SPC SCSI
constexpr uint32_t kX68kNeptuneBase  = 0x00ECE000u; // Neptune-X expansion page (DP8390 at +0x200)
constexpr uint32_t kX68kNeptuneCmd   = 0x00ECE200u;
constexpr uint32_t kX68kSramRamSize  = 0x00ED0008u; // Battery-backed SRAM: installed low RAM size

// System Port registers (from arch/m68k/x68k/config.c & sram.c)
constexpr uint32_t kSysPortSramWp    = kX68kSysPortBase + 0x0Du; // 0x00E8E00D: SRAM write-protect
constexpr uint32_t kSysPortPower     = kX68kSysPortBase + 0x0Fu; // 0x00E8E00F: power control

// Z85C30 SCC channel offsets (from arch/m68k/include/asm/x68k.h)
constexpr uint32_t kSccBCtrl         = 1u;
constexpr uint32_t kSccBData         = 3u;
constexpr uint32_t kSccACtrl         = 5u;
constexpr uint32_t kSccAData         = 7u;

// MC68901 MFP odd-byte register indices (from arch/m68k/include/asm/x68k.h)
constexpr uint32_t kMfpGpdr          = 0u;
constexpr uint32_t kMfpAer           = 1u;
constexpr uint32_t kMfpIera          = 3u;
constexpr uint32_t kMfpIerb          = 4u;
constexpr uint32_t kMfpIpra          = 5u;
constexpr uint32_t kMfpIprb          = 6u;
constexpr uint32_t kMfpIsra          = 7u;
constexpr uint32_t kMfpIsrb          = 8u;
constexpr uint32_t kMfpImra          = 9u;
constexpr uint32_t kMfpImrb          = 10u;
constexpr uint32_t kMfpVr            = 11u;
constexpr uint32_t kMfpTacr          = 12u;
constexpr uint32_t kMfpTbcr          = 13u;
constexpr uint32_t kMfpTcdcr         = 14u;
constexpr uint32_t kMfpTadr          = 15u;
constexpr uint32_t kMfpTcdr          = 17u;

constexpr uint8_t  kMfpGpipPower     = 0x04u; // GPIP2: high while front-panel power switch is off
constexpr uint8_t  kMfpBitTimerA     = 0x20u; // IERA/IPRA/IMRA bit 5 = Timer A (source 13)
constexpr uint8_t  kMfpBitTimerC     = 0x20u; // IERB/IPRB/IMRB bit 5 = Timer C (source 5)
constexpr uint8_t  kMfpTcdcrCDiv200  = 0x70u; // Timer C /200 prescaler (4 MHz / 200 = 20 kHz), Timer D off
constexpr uint8_t  kMfpTacrDiv200    = 0x07u; // Timer A /200 prescaler (1 count = 50 us = 1 Timer C tick)

// I/O Controller (IOC) interrupt enable bits (low nibble of 0x00E9C001)
constexpr uint8_t  kIocPrtIen        = 0x01u;
constexpr uint8_t  kIocFddIen        = 0x02u;
constexpr uint8_t  kIocFdcIen        = 0x04u;
constexpr uint8_t  kIocHddIen        = 0x08u;

// Hardware interrupt vectors (used directly as krnl IrqId, 0x40..0xFF)
constexpr uint32_t kVecMfp           = 0x40u; // 16 MFP sources (0x40..0x4F)
constexpr uint32_t kVecMfpPower      = kVecMfp + 2u;  // 0x42: GPIP2 front-panel power switch
constexpr uint32_t kVecMfpTimerC     = kVecMfp + 5u;  // 0x45: Timer C
constexpr uint32_t kVecMfpTimerA     = kVecMfp + 13u; // 0x4D: Timer A (clock events)
constexpr uint32_t kVecScc           = 0x50u; // Z85C30 SCC
constexpr uint32_t kVecIoc           = 0x60u; // IOC (4 sources: FDC, FDD, HDD, PRT)
constexpr uint32_t kVecDmac          = 0x64u; // HD63450 DMAC (4 ch x normal/error)
constexpr uint32_t kVecSpc           = 0x6Cu; // Internal MB89352 SPC SCSI
constexpr uint32_t kVecSpcExt        = 0xF6u; // External CZ-6BS1 MB89352 SPC SCSI
constexpr uint32_t kVecNeptune       = 0xF9u; // Neptune-X DP8390 Ethernet

// Linux m68k bootinfo record tags (uapi/asm/bootinfo.h)
constexpr uint16_t kBiLast           = 0x0000u;
constexpr uint16_t kBiMachtype       = 0x0001u;
constexpr uint16_t kBiMemchunk       = 0x0005u;
constexpr uint16_t kBiCommandLine    = 0x0006u;
constexpr uint32_t kMachX68k         = 16u;

// MFP Timer C free-running clocksource frequency: 4 MHz / 200 = 20 kHz (50 us / tick)
constexpr uint64_t kTimerFreqHz      = 20'000ULL;
// Cap Timer A event interval to 10 ms (200 ticks), safely below Timer C's 256-tick (12.8 ms) wrap.
constexpr uint64_t kMaxTimerDelta    = 200ULL;

uint64_t g_timerc_wraps = 0;
bool g_scc_irq_armed = false;
bool g_has_ext_spc = false;
bool g_has_neptune = false;

hal::MemRegion g_mem_regions[4];
uint32_t g_mem_region_count = 0;
hal::BootModule g_boot_modules[hal::kMaxBootModules];
hal::PlatformDevice g_platform_devs[6];
uint32_t g_platform_dev_count = 0;
char g_cmdline[256];

inline uint8_t mmio_r8(uint32_t pa) {
    return *reinterpret_cast<const volatile uint8_t*>(pa);
}
inline void mmio_w8(uint32_t pa, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(pa) = v;
}
inline uint32_t mmio_r32(uint32_t pa) {
    return *reinterpret_cast<const volatile uint32_t*>(pa);
}

inline uint32_t mfp_pa(uint32_t reg) { return kX68kMfpBase + 1u + 2u * reg; }
inline uint8_t  mfp_r(uint32_t reg) { return mmio_r8(mfp_pa(reg)); }
inline void     mfp_w(uint32_t reg, uint8_t val) { mmio_w8(mfp_pa(reg), val); }

bool x68k_is_mmio(uint32_t pa) {
    return pa >= kX68kIoBase && pa < kX68kIoBase + kX68kIoSize;
}

// =========================================================================
// Z85C30 SCC Channel A (5 MHz PCLK, ctrl = 0x00E98005, data = 0x00E98007)
// =========================================================================
inline uint32_t scc_a_ctrl() { return kX68kSccBase + kSccACtrl; }
inline uint32_t scc_a_data() { return kX68kSccBase + kSccAData; }

void scc_wr(uint8_t reg, uint8_t val) {
    mmio_w8(scc_a_ctrl(), reg);
    mmio_w8(scc_a_ctrl(), val);
}

void scc_init() {
    (void)mmio_r8(scc_a_ctrl());
    scc_wr(9u, 0x80u);  // Channel A reset
    for (int i = 0; i < 64; ++i) asm volatile("nop");
    scc_wr(4u, 0x44u);  // x16 clock, 1 stop bit, no parity
    scc_wr(3u, 0xC0u);  // Rx 8 bits/char (disabled until BRG configured)
    scc_wr(5u, 0xE2u);  // DTR, Tx 8 bits/char, RTS
    scc_wr(11u, 0x50u); // Rx & Tx clocks from BRG
    // 9600 baud from 5 MHz PCLK: TC = 5000000 / (2 * 16 * 9600) - 2 = 14 (from head.S)
    scc_wr(12u, 14u);
    scc_wr(13u, 0u);
    scc_wr(14u, 0x03u); // BRG source = PCLK, BRG enable
    scc_wr(3u, 0xC1u);  // Rx enable
    scc_wr(5u, 0xEAu);  // Tx enable
    scc_wr(2u, static_cast<uint8_t>(kVecScc)); // Vectored IACK = 0x50
    scc_wr(1u, 0x00u);  // Interrupts off until irq_enable
    scc_wr(9u, 0x00u);  // Keep NV=0 so SCC supplies vector 0x50; MIE off until irq_enable
}

void console_putc(char c) {
    const uint32_t ctrl = scc_a_ctrl();
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((mmio_r8(ctrl) & 0x04u) != 0u) break;
    }
    mmio_w8(scc_a_data(), static_cast<uint8_t>(c));
}

void console_write(const char* s, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == '\n') console_putc('\r');
        console_putc(s[i]);
    }
}

// =========================================================================
// MC68901 MFP & IOC Interrupt Controller (vectors 0x40..0xFF)
// =========================================================================
void mfp_set_irq(uint32_t n, bool on) {
    const uint32_t ier = (n < 8u) ? kMfpIerb : kMfpIera;
    const uint32_t imr = (n < 8u) ? kMfpImrb : kMfpImra;
    const uint8_t bit = static_cast<uint8_t>(1u << (n & 7u));
    mfp_w(ier, on ? static_cast<uint8_t>(mfp_r(ier) | bit) : static_cast<uint8_t>(mfp_r(ier) & ~bit));
    mfp_w(imr, on ? static_cast<uint8_t>(mfp_r(imr) | bit) : static_cast<uint8_t>(mfp_r(imr) & ~bit));
}

void ioc_irq_enable(uint8_t bits, bool on) {
    const uint8_t ien = static_cast<uint8_t>(mmio_r8(kX68kIocBase + 1u) & 0x0Fu);
    mmio_w8(kX68kIocBase + 1u, on ? static_cast<uint8_t>(ien | bits) : static_cast<uint8_t>(ien & ~bits));
}

void mfp_init() {
    // Automatic end-of-interrupt (VR bit 3 = 0), base vector 0x40 (from arch/m68k/x68k/ints.c).
    mfp_w(kMfpTacr, 0u);
    mfp_w(kMfpTbcr, 0u);
    mfp_w(kMfpTcdcr, 0u);
    mfp_w(kMfpVr, static_cast<uint8_t>(kVecMfp));
    mfp_w(kMfpIera, 0u);
    mfp_w(kMfpIerb, 0u);
    mfp_w(kMfpImra, 0u);
    mfp_w(kMfpImrb, 0u);
    mfp_w(kMfpIpra, 0u);
    mfp_w(kMfpIprb, 0u);
    mfp_w(kMfpIsra, 0u);
    mfp_w(kMfpIsrb, 0u);

    // Program IOC vector base (0x60) with all IOC sources masked until enabled.
    mmio_w8(kX68kIocBase + 1u, 0u);
    mmio_w8(kX68kIocBase + 3u, static_cast<uint8_t>(kVecIoc));

    // Start Timer C free-running at 20 kHz (4 MHz / 200, full 256-step cycle).
    // Enable in IERB so IPRB flags each wrap, while keeping IMRB masked from CPU.
    g_timerc_wraps = 0;
    mfp_w(kMfpTcdr, 0u);
    mfp_w(kMfpIprb, static_cast<uint8_t>(~kMfpBitTimerC));
    mfp_w(kMfpIerb, static_cast<uint8_t>(mfp_r(kMfpIerb) | kMfpBitTimerC));
    mfp_w(kMfpTcdcr, kMfpTcdcrCDiv200);
}

// =========================================================================
// MC68901 MFP Timer C (20 kHz clocksource) + Timer A (clock events)
// Ported from René Rebe's arch/m68k/x68k/time.c.
// =========================================================================
uint64_t timer_now() {
    uint16_t saved_sr = 0;
    asm volatile("move.w %%sr, %0\n\tori.w #0x0700, %%sr" : "=d"(saved_sr) :: "memory");
    uint8_t count = mfp_r(kMfpTcdr);
    if ((mfp_r(kMfpIprb) & kMfpBitTimerC) != 0u) {
        mfp_w(kMfpIprb, static_cast<uint8_t>(~kMfpBitTimerC));
        count = mfp_r(kMfpTcdr);
        ++g_timerc_wraps;
    }
    const uint64_t now = (g_timerc_wraps << 8) | static_cast<uint8_t>(-count);
    asm volatile("move.w %0, %%sr" :: "d"(saved_sr) : "memory");
    return now;
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : 1ULL;
    if (delta > kMaxTimerDelta) delta = kMaxTimerDelta;
    if (delta < 1ULL) delta = 1ULL;

    mfp_w(kMfpTacr, 0u);
    mfp_w(kMfpIpra, static_cast<uint8_t>(~kMfpBitTimerA));
    mfp_w(kMfpTadr, static_cast<uint8_t>(delta));
    mfp_set_irq(13u, true); // Timer A = MFP source 13 (vector 0x4D)
    mfp_w(kMfpTacr, kMfpTacrDiv200);
}

bool irq_enable(hal::IrqId irq) {
    if (irq >= kVecMfp && irq < kVecMfp + 16u) {
        mfp_set_irq(irq - kVecMfp, true);
        return true;
    }
    if (irq == kVecScc) {
        g_scc_irq_armed = true;
        scc_wr(2u, static_cast<uint8_t>(kVecScc));
        scc_wr(1u, 0x10u); // Rx interrupt on all received characters
        scc_wr(9u, 0x08u); // MIE=1, NV=0 (SCC supplies vector 0x50)
        return true;
    }
    if (irq >= kVecIoc && irq < kVecIoc + 4u) {
        static constexpr uint8_t kIocBits[4] = { kIocFdcIen, kIocFddIen, kIocHddIen, kIocPrtIen };
        ioc_irq_enable(kIocBits[irq - kVecIoc], true);
        return true;
    }
    if (irq == kVecSpc) {
        // Internal SPC may also require the IOC HDD/SASI enable bit (from arch/m68k/x68k/config.c).
        ioc_irq_enable(kIocHddIen, true);
        return true;
    }
    if (irq >= kVecDmac && irq <= 0xFFu) {
        return true; // DMAC and expansion cards (CZ-6BS1 0xF6, Neptune-X 0xF9) mask at the device
    }
    return false;
}

void x68k_handle_irq(uint32_t vec) {
    // Keep Timer C 8-bit wrap counter updated on every interrupt.
    (void)timer_now();

    if (vec == kVecMfpTimerA) {
        mfp_w(kMfpTacr, 0u);
        if (g_scc_irq_armed) {
            if ((mmio_r8(scc_a_ctrl()) & 0x01u) != 0u) {
                if (m68k::g_callbacks && m68k::g_callbacks->on_irq) {
                    m68k::g_callbacks->on_irq(kVecScc);
                }
            } else {
                // Rx FIFO drained by cons-srv; re-arm SCC Rx interrupt.
                scc_wr(1u, 0x10u);
            }
        }
        if (m68k::g_callbacks && m68k::g_callbacks->on_timer_tick) {
            m68k::g_callbacks->on_timer_tick();
        }
        return;
    }

    if (vec == kVecMfpPower) {
        // Re-arm MFP GPIP2 active edge to follow front-panel power switch level (from x68k_power.c).
        const bool off = (mfp_r(kMfpGpdr) & kMfpGpipPower) != 0u;
        const uint8_t aer = mfp_r(kMfpAer);
        mfp_w(kMfpAer, off ? static_cast<uint8_t>(aer & ~kMfpGpipPower)
                           : static_cast<uint8_t>(aer | kMfpGpipPower));
        if (off && m68k::g_callbacks && m68k::g_callbacks->on_irq) {
            m68k::g_callbacks->on_irq(vec);
        }
        return;
    }

    if (vec == kVecScc) {
        // Temporarily mask SCC Rx interrupt and clear IUS until cons-srv drains RDR.
        scc_wr(1u, 0x00u);
        scc_wr(0u, 0x38u); // WR0 Reset Highest IUS
        if (m68k::g_callbacks && m68k::g_callbacks->on_irq) {
            m68k::g_callbacks->on_irq(kVecScc);
        }
        return;
    }

    if (vec >= 0x40u && vec <= 0xFFu) {
        if (m68k::g_callbacks && m68k::g_callbacks->on_irq) {
            m68k::g_callbacks->on_irq(vec);
        }
    }
}

// =========================================================================
// Ricoh RP5C15 / RP5C01 RTC (0x00E8A000, odd bytes, year base 1980)
// Ported from René Rebe's drivers/rtc/rtc-rp5c01.c.
// =========================================================================
inline uint8_t rtc_r(uint32_t reg) {
    return static_cast<uint8_t>(mmio_r8(kX68kRtcBase + 2u * reg + 1u) & 0x0Fu);
}
inline void rtc_w(uint32_t reg, uint8_t val) {
    mmio_w8(kX68kRtcBase + 2u * reg + 1u, val);
}

uint64_t rtc_read_epoch() {
    // Check 12h/24h mode in Bank 1 reg 10 (bit 0 = 24h), keeping TIMER_EN (bit 3) set.
    rtc_w(13u, 0x09u);
    const bool mode_24h = (rtc_r(10u) & 0x01u) != 0u;
    rtc_w(13u, 0x08u); // Select Bank 0 (time registers) with TIMER_EN set

    uint32_t sec = 0, min = 0, hour = 0, day = 0, mon = 0, yr = 0;
    for (int tries = 0; tries < 3; ++tries) {
        const uint8_t s1 = rtc_r(0u);
        sec  = s1 + rtc_r(1u) * 10u;
        min  = rtc_r(2u) + rtc_r(3u) * 10u;
        const uint8_t h1  = rtc_r(4u);
        const uint8_t h10 = rtc_r(5u);
        if (mode_24h) {
            hour = h1 + (h10 & 0x03u) * 10u;
        } else {
            hour = (h1 + (h10 & 0x01u) * 10u) % 12u;
            if ((h10 & 0x02u) != 0u) hour += 12u;
        }
        day = rtc_r(7u) + (rtc_r(8u) & 0x03u) * 10u;
        mon = rtc_r(9u) + (rtc_r(10u) & 0x01u) * 10u;
        yr  = rtc_r(11u) + rtc_r(12u) * 10u;
        if (rtc_r(0u) == s1) break; // No second rollover during read
    }
    if (mon < 1u || mon > 12u || day < 1u || day > 31u || hour > 23u || min > 59u || sec > 59u) {
        return 0u;
    }
    return hal::civil_to_unix(1980u + yr, mon, day, hour, min, sec);
}

// =========================================================================
// Device Quiesce, Soft Power-Off, and ROM Reset (arch/m68k/x68k/config.c)
// =========================================================================
void x68k_quiesce() {
    mfp_w(kMfpTacr, 0u);
    mfp_w(kMfpTbcr, 0u);
    mfp_w(kMfpTcdcr, 0u);
    mfp_w(kMfpIera, 0u);
    mfp_w(kMfpIerb, 0u);
    mfp_w(kMfpImra, 0u);
    mfp_w(kMfpImrb, 0u);
    mfp_w(kMfpIpra, 0u);
    mfp_w(kMfpIprb, 0u);
    mfp_w(kMfpIsra, 0u);
    mfp_w(kMfpIsrb, 0u);

    // Hardware reset Z85C30 SCC.
    scc_wr(9u, 0xC0u);

    // Disable internal (and external if present) MB89352 SPC SCSI controllers.
    mmio_w8(kX68kSpcIntBase + 3u, 0x80u); // SPC SCTL_RESET
    if (g_has_ext_spc) {
        mmio_w8(kX68kSpcExtBase + 3u, 0x80u);
    }

    // Mask IOC interrupts and stop MSM6258 ADPCM.
    mmio_w8(kX68kIocBase + 1u, 0u);
    mmio_w8(kX68kAdpcmCmd, 0x01u);

    // Abort all 4 HD63450 DMAC channels and clear status.
    for (uint32_t ch = 0; ch < 4u; ++ch) {
        mmio_w8(kX68kDmacBase + 0x40u * ch + 7u, 0x10u); // CCR_ABORT
        mmio_w8(kX68kDmacBase + 0x40u * ch, 0xFFu);      // Clear CSR
    }

    // Ensure battery-backed SRAM write protection is locked.
    mmio_w8(kSysPortSramWp, 0x00u);
}

[[noreturn]] void halt() {
    asm volatile("ori.w #0x0700, %sr");
    for (;;) asm volatile("stop #0x2700");
}

[[noreturn]] void shutdown() {
    asm volatile("ori.w #0x0700, %sr");
    // Lock SRAM write protection and write the X68030 power-controller off sequence (0x00, 0x0F, 0x0F).
    mmio_w8(kSysPortSramWp, 0x00u);
    static constexpr uint8_t kPowerOffSeq[3] = { 0x00u, 0x0Fu, 0x0Fu };
    for (uint8_t b : kPowerOffSeq) {
        mmio_w8(kSysPortPower, b);
    }
    halt();
}

[[noreturn]] void reboot() {
    asm volatile("ori.w #0x0700, %sr");
    x68k_quiesce();
    x68k_rom_reset_asm();
}

// =========================================================================
// Memory Discovery (Bootinfo + SRAM + High RAM Board Probe) & 68030 PMMU
// =========================================================================
struct RamChunk {
    uint32_t base;
    uint32_t size;
};

uint32_t probe_high_ram() {
    // From René Rebe's arch/m68k/x68k/boot/main.c: write unique tag per MiB and read back to detect wrap.
    uint32_t size = 0;
    for (; size < kX68kHighRamMax; size += kX68kHighRamStep) {
        if (!x68k_probe_long_asm(kX68kHighRamBase + size, 0x5A000000u | size)) break;
    }
    for (uint32_t off = 0; off < size; off += kX68kHighRamStep) {
        if (mmio_r32(kX68kHighRamBase + off) != (0x5A000000u | off)) return off;
    }
    return size;
}

uint32_t parse_bootinfo(uint32_t bi_addr, RamChunk* chunks, uint32_t max_chunks) {
    if (bi_addr == 0u || (bi_addr & 3u) != 0u || bi_addr >= kX68kLowRamMax) return 0u;
    const auto* p = reinterpret_cast<const uint8_t*>(bi_addr);
    const auto rd16 = [](const uint8_t* q) -> uint16_t {
        return static_cast<uint16_t>((static_cast<uint16_t>(q[0]) << 8) | q[1]);
    };
    const auto rd32 = [](const uint8_t* q) -> uint32_t {
        return (static_cast<uint32_t>(q[0]) << 24) | (static_cast<uint32_t>(q[1]) << 16) |
               (static_cast<uint32_t>(q[2]) << 8) | q[3];
    };
    if (rd16(p) != kBiMachtype || rd16(p + 2) != 8u || rd32(p + 4) != kMachX68k) return 0u;

    uint32_t n = 0;
    for (uint32_t iter = 0; iter < 64u; ++iter) {
        const uint16_t tag = rd16(p);
        const uint16_t sz  = rd16(p + 2);
        if (tag == kBiLast || sz < 4u || sz > 1024u) break;
        if (tag == kBiMemchunk && sz >= 12u && n < max_chunks) {
            const uint32_t addr = rd32(p + 4);
            const uint32_t len  = rd32(p + 8);
            if (len > 0u) chunks[n++] = {addr, len};
        } else if (tag == kBiCommandLine && sz > 4u) {
            const uint32_t clen = sz - 4u;
            size_t i = 0;
            while (i + 1u < sizeof(g_cmdline) && i < clen && p[4u + i] != 0u) {
                g_cmdline[i] = static_cast<char>(p[4u + i]);
                ++i;
            }
            g_cmdline[i] = '\0';
        }
        p += (sz + 3u) & ~3u;
    }
    return n;
}

void detect_memory(uint32_t boot_arg) {
    RamChunk chunks[4]{};
    const uint32_t kern_end = (static_cast<uint32_t>(reinterpret_cast<uintptr_t>(_kernel_end)) + 4095u) & ~4095u;

    // 1. Check for Linux m68k bootinfo at boot_arg or directly after _kernel_end.
    uint32_t n = parse_bootinfo(boot_arg, chunks, 4u);
    if (n == 0u) n = parse_bootinfo(kern_end, chunks, 4u);

    // 2. Otherwise detect low RAM from SRAM (0x00ED0008) + optional high RAM board at 0x01000000.
    if (n == 0u) {
        uint32_t low_ram = 0u;
        if (boot_arg >= 0x00100000u && boot_arg <= kX68kLowRamMax && (boot_arg & 0xFFFFu) == 0u) {
            low_ram = boot_arg;
        } else {
            low_ram = mmio_r32(kX68kSramRamSize);
            if (low_ram == 0u || low_ram > kX68kLowRamMax || (low_ram & 0xFFFFu) != 0u) {
                low_ram = kX68kLowRamMax;
            }
        }
        chunks[n++] = {0x00000000u, low_ram};

        const uint32_t high_ram = probe_high_ram();
        if (high_ram > 0u) {
            chunks[n++] = {kX68kHighRamBase, high_ram};
        }
    }

    // Reserve 128 KiB after _kernel_end for 68030 SRP page tables (covers up to 32 MiB easily).
    const uint32_t pt_limit = kern_end + 128u * 1024u;
    m68k::mmu_begin_srp(kern_end, pt_limit, false /* MC68030 */);

    // Identity-map all detected RAM chunks cacheable in SRP.
    for (uint32_t i = 0; i < n; ++i) {
        (void)m68k::srp_map_range(chunks[i].base, chunks[i].size, false);
    }
    // Identity-map VRAM, I/O devices, SRAM, and ROM (0x00C00000..0x00FFFFFF) uncached in SRP.
    (void)m68k::srp_map_range(kX68kIoBase, kX68kIoSize, true);

    const uint32_t reserved_end = m68k::mmu_enable();

    // Publish usable RAM regions (trimming low memory below reserved_end).
    g_mem_region_count = 0;
    for (uint32_t i = 0; i < n; ++i) {
        uint32_t b = chunks[i].base;
        uint32_t e = chunks[i].base + chunks[i].size;
        if (b < reserved_end) b = reserved_end;
        b = (b + 4095u) & ~4095u;
        e &= ~4095u;
        if (e > b) {
            g_mem_regions[g_mem_region_count++] = hal::MemRegion{
                .base = b,
                .size = e - b,
                .kind = hal::kMemUsable,
                .reserved = 0,
            };
        }
    }
}

void probe_expansion_cards() {
    // External CZ-6BS1 SCSI card at 0x00EA0000: BDID register at +1 reads back as BIT(HOST_ID).
    const uint32_t ext_bdid = kX68kSpcExtBase + 1u;
    if (x68k_probe_byte_asm(ext_bdid)) {
        mmio_w8(ext_bdid, 7u);
        if (mmio_r8(ext_bdid) == 0x80u) {
            g_has_ext_spc = true;
        }
    }
    // Neptune-X DP8390 Ethernet card at 0x00ECE200 (within 0x00ECE000 expansion page).
    if (x68k_probe_byte_asm(kX68kNeptuneCmd)) {
        g_has_neptune = true;
    }
}

void add_pdev(uint32_t phys, uint32_t size, hal::IrqId irq, abi::PlatformDeviceKind kind, const char* compat) {
    if (g_platform_dev_count >= sizeof(g_platform_devs) / sizeof(g_platform_devs[0])) return;
    hal::PlatformDevice dev{};
    dev.phys = phys;
    dev.size = size;
    dev.irq = irq;
    dev.kind = kind;
    for (size_t i = 0; compat[i] && i + 1u < sizeof(dev.compat); ++i) dev.compat[i] = compat[i];
    g_platform_devs[g_platform_dev_count++] = dev;
}

uint32_t pci_read32(uint8_t, uint8_t, uint8_t, uint16_t) { return 0xFFFFFFFFu; }
void pci_write32(uint8_t, uint8_t, uint8_t, uint16_t, uint32_t) {}
hal::CpuId current_cpu_id() { return 0; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "unsupported"; }
void ipi_send(hal::CpuId) {}
void cpu_idle() { asm volatile("nop"); }

} // namespace

extern "C" [[noreturn]] void hal_main(uint32_t boot_arg) {
    g_cmdline[0] = '\0';

    // Probe optional expansion cards before enabling MMU (bus-error safe).
    probe_expansion_cards();

    // Quiesce ROM-left hardware state, initialize Z85C30 SCC console and MC68901 MFP.
    x68k_quiesce();
    scc_init();
    mfp_init();

    // Register board hooks for the shared m68k MMU/trap layer.
    m68k::g_board = m68k::BoardOps{
        .is_mmio = x68k_is_mmio,
        .handle_irq = x68k_handle_irq,
        .console_write = console_write,
        .console_putc = console_putc,
        .halt = halt,
    };

    // Detect RAM, build 68030 SRP identity map, and enable PMMU + caches.
    detect_memory(boot_arg);

    // Register Sharp X68030 platform devices.
    g_platform_dev_count = 0;
    // Internal Fujitsu MB89352 SPC SCSI (0x00E96020, vector 0x6C) + optional external CZ-6BS1 (0x00EA0000, vector 0xF6).
    add_pdev(kX68kSpcIntBase, 0x20u, kVecSpc, abi::kPlatformX68kSpc, "sharp,x68k-spc");
    if (g_has_ext_spc) {
        add_pdev(kX68kSpcExtBase, 0x20u, kVecSpcExt, abi::kPlatformX68kSpc, "sharp,cz6bs1-spc");
    }
    // Optional Neptune-X DP8390 Ethernet (0x00ECE000 page, DP8390 at +0x200, vector 0xF9).
    if (g_has_neptune) {
        add_pdev(kX68kNeptuneBase, 0x1000u, kVecNeptune, abi::kPlatformX68kNeptune, "sharp,x68k-neptune");
    }
    // GVRAM framebuffer (0x00C00000, 512 KiB) and CRTC / Video Controller registers (0x00E80000, 16 KiB).
    add_pdev(kX68kGvramBase, kX68kGvramSize, 0u, abi::kPlatformX68kFb, "sharp,x68k-gvram");
    add_pdev(kX68kCrtcBase,  kX68kCrtcSize,  0u, abi::kPlatformX68kFb, "sharp,x68k-crtc");

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
        .clock_source = []() -> const char* { return "mfp-timer-c"; },
        .timer_set_next = timer_set_next,
        .register_callbacks = m68k::register_callbacks,
        .irq_enable = irq_enable,
        .aspace_create = m68k::aspace_create,
        .aspace_destroy = m68k::aspace_destroy,
        .aspace_map_page = m68k::aspace_map_page,
        .aspace_switch = m68k::aspace_switch,
        .phys_write = m68k::phys_write,
        .phys_zero = m68k::phys_zero,
        .icache_sync = m68k::icache_sync,
        .cache_clean = m68k::cache_clean,
        .copy_from_user = m68k::copy_from_user,
        .copy_to_user = m68k::copy_to_user,
        .task_init_context = m68k::task_init_context,
        .ctx_get_retval = m68k::ctx_get_retval,
        .ctx_set_retval = m68k::ctx_set_retval,
        .ctx_set_tls = m68k::ctx_set_tls,
        .ctx_get_tls = m68k::ctx_get_tls,
        .ctx_store = m68k::ctx_store,
        .ctx_load = m68k::ctx_load,
        .ctx_reg = m68k::ctx_reg,
        .ctx_set_reg = m68k::ctx_set_reg,
        .task_grant_io = m68k::task_grant_io,
        .task_set_current = m68k::task_set_current,
        .task_run_current = m68k::task_run_current,
        .pci_read32 = pci_read32,
        .pci_write32 = pci_write32,
        .cpu_id = current_cpu_id,
        .cpu_start = cpu_start,
        .ipi_send = ipi_send,
        .cpu_idle = cpu_idle,
        .halt = halt,
        .shutdown = shutdown,
        .reboot = reboot,
        .aspace_query_page = m68k::aspace_query_page,
        .rtc_unix_secs = rtc_read_epoch,
        .wait_for_interrupt = m68k::wait_for_interrupt,
    };

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 32,
        .boot_cpu_id = 0,
        .page_size = m68k::kPageSize,
        .platform_blob = 0,
        .timer_freq_hz = kTimerFreqHz,
        .user_vbase = m68k::kUserVirtBase,
        .user_vsize = m68k::kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = g_mem_region_count,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = abi::kConsoleZ8530Stride2,
        .console_io_port = 0,
        .console_irq = kVecScc,
        .reserved_pad = 0,
        .console_phys = scc_a_ctrl(),
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "m68k",
        .platform_name = "sharp-x68030",
        .fb_phys = 0u,
        .fb_width = 0u,
        .fb_height = 0u,
        .fb_pitch = 0u,
        .fb_bpp = 0u,
        .call_frame = 8,
        .cmdline = g_cmdline[0] ? g_cmdline : nullptr,
        .platform_devices = g_platform_dev_count ? g_platform_devs : nullptr,
        .platform_device_count = g_platform_dev_count,
    };

    kern_main(ops, boot);
}
