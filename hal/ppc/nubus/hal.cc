// NuBus Power Macintosh HAL: PDM (6100/7100/8100, 601), Performa 5200/6200 (603), M2 PowerBook (603e)
// Reuses René Rebe's Linux NuBus PowerMac AMIC/IOSB PIC, Z85C30 SCC, VIA1 calibration, and 601 support.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "hal/hal.h"
#include "abi/endian.h"
#include "abi/platform.h"
#include "abi/ring.h"
#include "../../common/aspace_registry.h"
#include "../../common/boot_mods.h"
#include "../../common/ppc_fpu.h"
#include "../../common/rtc.h"
#include "../../common/usercopy.h"

extern "C" {
extern uint8_t _kernel_end[];
extern char _trap_stack_top[];

void hal_vec_dsi();
void hal_vec_isi();
void hal_vec_ext();
void hal_vec_prog();
void hal_vec_dec();
void hal_vec_sc();
void hal_vec_trace();
extern const uint32_t hal_603_itlb_miss[], hal_603_itlb_miss_end[];
extern const uint32_t hal_603_dlb_miss[], hal_603_dlb_miss_end[];
extern const uint32_t hal_603_dsb_miss[], hal_603_dsb_miss_end[];
[[noreturn]] void hal_enter_user_mode_asm(uint32_t entry, uint32_t user_sp, uint32_t arg0, uint32_t srr1);
}

namespace {

enum class NubusModel : uint8_t {
    kPdm      = 0, // Power Macintosh 6100/7100/8100 (601, AMIC)
    kPerforma = 1, // Performa/PowerMac 5200/6200 (603, Capella + PrimeTime II + F108)
    kM2       = 2, // PowerBook 5300/1400/2300 (603e, Whitney + Baboon)
};

// BootX boot_infos_t subset (from Linux arch/powerpc/include/asm/bootx.h)
constexpr uint32_t kBootxMagic             = 0x426F6F58u; // 'BooX'
constexpr uint32_t kBootArchNubusPerforma  = 0x00000020u;
constexpr uint32_t kBootArchNubusPowerbook = 0x00000040u;

struct BootxMapEntry {
    uint32_t physAddr;
    uint32_t size;
};

struct BootxInfos {
    uint32_t version;
    uint32_t compatible_version;
    uint32_t logicalDisplayBase;
    uint32_t machineID;
    uint32_t architecture;
    uint32_t deviceTreeOffset;
    uint32_t deviceTreeSize;
    uint32_t dispDeviceRect[4];
    uint32_t dispDeviceDepth;
    uint32_t dispDeviceBase;
    uint32_t dispDeviceRowBytes;
    uint32_t dispDeviceColorsOffset;
    uint32_t dispDeviceRegEntryOffset;
    uint32_t ramDisk;
    uint32_t ramDiskSize;
    uint32_t kernelParamsOffset;
    BootxMapEntry physMemoryMap[26];
    uint32_t physMemoryMapSize;
};

constexpr uintptr_t kPhysMapBase   = 0xC0000000u;
constexpr uintptr_t kUserVirtBase  = 0x10000000u; // Segment 1 (SR1)
constexpr size_t    kUserVirtSize  = 224u * 1024u * 1024u;
constexpr size_t    kDevAperture   = 32u * 1024u * 1024u;
constexpr uintptr_t kApertureEnd   = kUserVirtBase + kUserVirtSize + kDevAperture;

constexpr uint32_t kVsidMul        = 31u;
constexpr uint32_t kKernVsidBase   = 0x1000u;
constexpr uint32_t kVsidMask       = 0xFFFFFFu;
constexpr uint32_t kMaxAspaces     = kVsidMask / kVsidMul;
constexpr uint32_t kPteValid       = 1u << 31;
constexpr uint32_t kPteSecond      = 1u << 6;
constexpr uint32_t kPtegWords      = 16u;

// Hardware addresses (from René Rebe's nubus-pdm.dts, nubus-performa.dts, nubus-m2.dts)
constexpr uint32_t kVia1Base       = 0x50F00000u;
constexpr uint32_t kVia2Base       = 0x50F02000u;
constexpr uint32_t kPdmSccBase     = 0x50F04000u;
constexpr uint32_t kPfmSccBase     = 0x50F0C020u;
constexpr uint32_t kPdmAmicIcr     = 0x50F2A000u;
constexpr uint32_t kPdmAmicVia2    = 0x50F26000u;
constexpr uint32_t kCapellaTop     = 0x53000000u;
constexpr uint32_t kM2Top          = 0x50F2A003u;
constexpr uint32_t kM2Baboon       = 0x50F1A0D9u;

inline uint8_t mmio_r8(uintptr_t addr) {
    const uint8_t v = *reinterpret_cast<const volatile uint8_t*>(addr);
    asm volatile("eieio" ::: "memory");
    return v;
}

inline void mmio_w8(uintptr_t addr, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(addr) = v;
    asm volatile("eieio" ::: "memory");
}

bool       g_is_601 = false;
NubusModel g_model = NubusModel::kPdm;
uint32_t   g_scc_base = kPdmSccBase; // Channel B ctrl=+0, Channel A ctrl=+2, Channel A data=+6
uint32_t   g_console_irq = 2u;       // AMIC ICR bit 2 (PDM) or Capella/M2 IPL 4
uint64_t   g_timebase_hz = 1'000'000'000ULL;
uint32_t   g_ram_size = 32u * 1024u * 1024u;
uint32_t*  g_htab = nullptr;
uint32_t   g_pteg_mask = 0;

struct AspaceRec {
    uint64_t blocks = 0;
    uint32_t ptes = 0;
};
hal::AspaceRegistry<AspaceRec> g_aspaces;
hal::MemRegion      g_mem_regions[4];
uint32_t            g_mem_region_count = 0;
hal::BootModule     g_boot_modules[hal::kMaxBootModules];
hal::PlatformDevice g_platform_devs[8];
uint32_t            g_platform_dev_count = 0;
char                g_cmdline[256];

// Boot framebuffer (from BootX if present)
uint32_t g_fb_phys = 0, g_fb_w = 0, g_fb_h = 0, g_fb_pitch = 0, g_fb_bpp = 0;

// =========================================================================
// Z85C30 SCC Console (from René Rebe's arch/powerpc/platforms/nubus/udbg_scc.c)
// =========================================================================
inline uintptr_t scc_ctrl() { return g_scc_base + 2u; }
inline uintptr_t scc_data() { return g_scc_base + 6u; }

void scc_init() {
    static constexpr uint8_t kInit[] = {
        9, 0xC0,  // hardware reset
        4, 0x44,  // x16 clock, 1 stop
        3, 0xC0,  // rx 8 bits
        5, 0x60,  // tx 8 bits
        11, 0x50, // clocks = br gen
        12, 10,   // 9600 baud from 3.6864 MHz: 3686400 / (2 * 16 * 9600) - 2 = 10
        13, 0,
        14, 0x01, // baud rate gen enable, src = RTxC (3.6864 MHz)
        3, 0xC1,  // rx enable
        5, 0xEA,  // tx enable, DTR & RTS
    };
    const uintptr_t c = scc_ctrl();
    (void)mmio_r8(c); // reset register pointer
    for (uint8_t b : kInit) mmio_w8(c, b);
}

void console_putc(char ch) {
    const uintptr_t c = scc_ctrl();
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((mmio_r8(c) & 0x04u) != 0u) break;
    }
    mmio_w8(scc_data(), static_cast<uint8_t>(ch));
}

void console_write(const char* s, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        if (s[i] == '\n') console_putc('\r');
        console_putc(s[i]);
    }
}

// =========================================================================
// PowerPC 601 RTC (SPR 4/5) and 603/604 Timebase (mftbu/mftb) + VIA1 calibration
// =========================================================================
uint64_t timer_now() {
    if (g_is_601) {
        uint32_t s1 = 0, ns = 0, s2 = 0;
        do {
            asm volatile("mfspr %0, 4" : "=r"(s1));
            asm volatile("mfspr %0, 5" : "=r"(ns));
            asm volatile("mfspr %0, 4" : "=r"(s2));
        } while (s1 != s2);
        return static_cast<uint64_t>(s1) * 1'000'000'000ULL + ns;
    }
    uint32_t hi1 = 0, lo = 0, hi2 = 0;
    do {
        asm volatile("mftbu %0" : "=r"(hi1));
        asm volatile("mftb  %0" : "=r"(lo));
        asm volatile("mftbu %0" : "=r"(hi2));
    } while (hi1 != hi2);
    return (static_cast<uint64_t>(hi1) << 32) | lo;
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : 1u;
    if (delta > 0x7FFFFFFFULL) delta = 0x7FFFFFFFULL;
    const uint32_t dec = static_cast<uint32_t>(delta);
    asm volatile("mtdec %0" : : "r"(dec));
}

// VIA timer 1 calibration for 603/603e (reused 1:1 from René Rebe's nubus/setup.c)
uint64_t calibrate_via_timebase() {
    constexpr uint32_t kViaT1Hz   = 783360u;
    constexpr uint32_t kViaRs     = 0x200u;
    constexpr uint32_t kViaT1Cl   = 4u * kViaRs;
    constexpr uint32_t kViaT1Ch   = 5u * kViaRs;
    constexpr uint32_t kViaT1Ll   = 6u * kViaRs;
    constexpr uint32_t kViaT1Lh   = 7u * kViaRs;
    constexpr uint32_t kViaAcr    = 11u * kViaRs;
    constexpr uint32_t kViaIfr    = 13u * kViaRs;
    const uint32_t count = kViaT1Hz / 100u; // 10 ms

    mmio_w8(kVia1Base + kViaAcr, static_cast<uint8_t>((mmio_r8(kVia1Base + kViaAcr) & ~0xC0u) | 0x40u));
    mmio_w8(kVia1Base + kViaT1Ch, 2u);
    mmio_w8(kVia1Base + kViaT1Ll, static_cast<uint8_t>(count & 0xFFu));
    mmio_w8(kVia1Base + kViaT1Lh, static_cast<uint8_t>(count >> 8));
    uint32_t spin = 0;
    while (!(mmio_r8(kVia1Base + kViaIfr) & 0x40u) && ++spin < 2000000u) {}
    if (spin >= 2000000u) return 9'375'000ULL; // 37.5 MHz / 4 fallback for Performa 6200

    uint32_t dstart = 0, dend = 0;
    asm volatile("mfdec %0" : "=r"(dstart));
    (void)mmio_r8(kVia1Base + kViaT1Cl);
    spin = 0;
    while (!(mmio_r8(kVia1Base + kViaIfr) & 0x40u) && ++spin < 5000000u) {}
    asm volatile("mfdec %0" : "=r"(dend));
    const uint64_t hz = static_cast<uint64_t>(dstart - dend) * 100ULL;
    return (hz >= 1'000'000ULL && hz <= 200'000'000ULL) ? hz : 9'375'000ULL;
}

// =========================================================================
// AMIC (PDM) and Capella/M2 IOSB Interrupt Controllers (from amic.c & iosb_pic.c)
// =========================================================================
uint8_t g_amic_icr_en = 0;
uint8_t g_amic_dma_en = 0;
uint8_t g_amic_audio_en = 0;
bool    g_amic_latched = false;
uint8_t g_iosb_level_en = 0;
uint8_t g_iosb_slot_en = 0;
uint8_t g_iosb_baboon_en = 0;

void pic_init() {
    if (g_model == NubusModel::kPdm) {
        // Level mode + acknowledge; mask and clear all VIA2 sources (from amic.c)
        mmio_w8(kPdmAmicIcr + 0x0u, 0x80u);
        mmio_w8(kPdmAmicVia2 + 0x13u, 0x7Fu);
        mmio_w8(kPdmAmicVia2 + 0x03u, 0x7Fu);
        mmio_w8(kPdmAmicVia2 + 0x12u, 0x7Fu);
        mmio_w8(kPdmAmicVia2 + 0x02u, 0x7Fu);
    } else {
        // Mask and clear VIA1/VIA2 sources (from iosb_pic.c)
        mmio_w8(kVia1Base + 0x1C00u, 0x7Fu);
        mmio_w8(kVia1Base + 0x1A00u, 0x7Fu);
        mmio_w8(kVia2Base + 0x1C00u, 0x7Fu);
        mmio_w8(kVia2Base + 0x1A00u, 0x7Fu);
        mmio_w8(kVia2Base + 0x1C00u, 0x82u); // enable slot cascade
        if (g_model == NubusModel::kPerforma) {
            mmio_w8(kCapellaTop + 0x1Fu, 0u);
            (void)mmio_r8(kCapellaTop + 0x1Fu);
        } else if (mmio_r8(kM2Top) & 0x80u) {
            mmio_w8(kM2Top, 0x80u);
        }
    }
}

bool irq_enable(hal::IrqId irq) {
    if (g_model == NubusModel::kPdm) {
        if (irq < 16u) {
            g_amic_icr_en |= static_cast<uint8_t>(1u << irq);
        } else if (irq < 24u) {
            mmio_w8(kPdmAmicVia2 + 0x13u, static_cast<uint8_t>(0x80u | (1u << (irq - 16u))));
        } else if (irq < 32u) {
            mmio_w8(kPdmAmicVia2 + 0x12u, static_cast<uint8_t>(0x80u | (1u << (irq - 24u))));
            mmio_w8(kPdmAmicVia2 + 0x13u, 0x82u);
        } else if (irq < 40u) {
            g_amic_dma_en |= static_cast<uint8_t>(1u << (irq - 32u));
        } else if (irq < 42u) {
            g_amic_audio_en |= static_cast<uint8_t>(1u << (irq - 40u));
        } else {
            return false;
        }
        return true;
    }
    if (irq < 8u) {
        g_iosb_level_en |= static_cast<uint8_t>(1u << irq);
    } else if (irq < 16u) {
        mmio_w8(kVia1Base + 0x1C00u, static_cast<uint8_t>(0x80u | (1u << (irq - 8u))));
    } else if (irq < 24u) {
        mmio_w8(kVia2Base + 0x1C00u, static_cast<uint8_t>(0x80u | (1u << (irq - 16u))));
    } else if (irq < 32u) {
        g_iosb_slot_en |= static_cast<uint8_t>(1u << (irq - 24u));
    } else if (irq < 35u && g_model == NubusModel::kM2) {
        g_iosb_baboon_en |= static_cast<uint8_t>(1u << (irq - 32u));
    } else {
        return false;
    }
    return true;
}

const hal::KernelCallbacks* g_callbacks = nullptr;

void pic_dispatch() {
    if (g_model == NubusModel::kPdm) {
        const uint8_t icr = mmio_r8(kPdmAmicIcr + 0x0u);
        uint32_t handled = 0;
        if (icr & 0x02u) { // VIA2
            uint8_t bits = static_cast<uint8_t>(mmio_r8(kPdmAmicVia2 + 0x03u) & mmio_r8(kPdmAmicVia2 + 0x13u));
            if (bits & 0x02u) {
                uint8_t slot = static_cast<uint8_t>(~mmio_r8(kPdmAmicVia2 + 0x02u) & mmio_r8(kPdmAmicVia2 + 0x12u) & 0x7Cu);
                while (slot) {
                    const uint32_t b = static_cast<uint32_t>(__builtin_ctz(slot));
                    slot &= static_cast<uint8_t>(~(1u << b));
                    if (b == 6u) mmio_w8(kPdmAmicVia2 + 0x02u, 0x40u);
                    if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(24u + b);
                    ++handled;
                }
            }
            bits &= static_cast<uint8_t>(0x7Fu & ~0x02u);
            while (bits) {
                const uint32_t b = static_cast<uint32_t>(__builtin_ctz(bits));
                bits &= static_cast<uint8_t>(~(1u << b));
                if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(16u + b);
                ++handled;
            }
        }
        if (icr & 0x10u) { // DMA
            uint8_t a = static_cast<uint8_t>(mmio_r8(kPdmAmicIcr + 0xAu) & g_amic_audio_en);
            while (a) {
                const uint32_t b = static_cast<uint32_t>(__builtin_ctz(a));
                a &= static_cast<uint8_t>(~(1u << b));
                if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(40u + b);
                ++handled;
            }
            uint8_t d = static_cast<uint8_t>(mmio_r8(kPdmAmicIcr + 0x8u) & g_amic_dma_en);
            while (d) {
                const uint32_t b = static_cast<uint32_t>(__builtin_ctz(d));
                d &= static_cast<uint8_t>(~(1u << b));
                if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(32u + b);
                ++handled;
            }
        }
        uint8_t top = static_cast<uint8_t>(icr & g_amic_icr_en & 0x3Fu);
        while (top) {
            const uint32_t b = static_cast<uint32_t>(__builtin_ctz(top));
            top &= static_cast<uint8_t>(~(1u << b));
            if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(b);
            ++handled;
        }
        if (!handled) g_amic_latched = true;
        mmio_w8(kPdmAmicIcr + 0x0u, static_cast<uint8_t>(0x80u | (g_amic_latched ? 0x40u : 0u)));
        return;
    }

    // Capella / M2 IOSB PIC
    if (g_model == NubusModel::kPerforma) {
        mmio_w8(kCapellaTop + 0x1Fu, 0u);
        (void)mmio_r8(kCapellaTop + 0x1Fu);
    } else if (mmio_r8(kM2Top) & 0x80u) {
        mmio_w8(kM2Top, 0x80u);
    }
    const uint8_t lvl = (g_model == NubusModel::kPerforma)
                            ? static_cast<uint8_t>(~mmio_r8(kCapellaTop + 0x27u) & 7u)
                            : static_cast<uint8_t>(mmio_r8(kM2Top) & 7u);
    if (lvl == 4u && (g_iosb_level_en & (1u << 4))) {
        if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(4u);
    }
    uint8_t v2 = static_cast<uint8_t>(mmio_r8(kVia2Base + 0x1A00u) & mmio_r8(kVia2Base + 0x1C00u) & 0x7Fu);
    if (v2 & 0x02u) mmio_w8(kVia2Base + 0x1A00u, 0x02u);
    uint8_t raw_slots = static_cast<uint8_t>(~mmio_r8(kVia2Base + 0x1E00u) & 0x7Fu);
    if (g_model == NubusModel::kM2 && (raw_slots & (1u << 3))) {
        uint8_t bf = static_cast<uint8_t>(mmio_r8(kM2Baboon) & 0x07u & g_iosb_baboon_en);
        while (bf) {
            const uint32_t b = static_cast<uint32_t>(__builtin_ctz(bf));
            bf &= static_cast<uint8_t>(~(1u << b));
            mmio_w8(kM2Baboon, static_cast<uint8_t>(mmio_r8(kM2Baboon) & ~(1u << b)));
            if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(32u + b);
        }
    }
    uint8_t slots = static_cast<uint8_t>(raw_slots & g_iosb_slot_en);
    while (slots) {
        const uint32_t b = static_cast<uint32_t>(__builtin_ctz(slots));
        slots &= static_cast<uint8_t>(~(1u << b));
        if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(24u + b);
    }
    v2 &= static_cast<uint8_t>(~0x02u);
    while (v2) {
        const uint32_t b = static_cast<uint32_t>(__builtin_ctz(v2));
        v2 &= static_cast<uint8_t>(~(1u << b));
        mmio_w8(kVia2Base + 0x1A00u, static_cast<uint8_t>(1u << b));
        if (g_callbacks && g_callbacks->on_irq) g_callbacks->on_irq(16u + b);
    }
}

// =========================================================================
// CUDA RTC / Shutdown / Reboot via VIA1 at 0x50F00000
// =========================================================================
uint64_t nubus_cuda_get_time() {
    if (g_model == NubusModel::kM2) return 0; // M2 uses PMU
    constexpr uintptr_t kB   = kVia1Base + 0x0000u;
    constexpr uintptr_t kSr  = kVia1Base + 0x1400u;
    constexpr uintptr_t kAcr = kVia1Base + 0x1600u;
    constexpr uintptr_t kIfr = kVia1Base + 0x1A00u;
    auto wait_sr = [] {
        for (uint32_t i = 0; i < 400000u; ++i) {
            if (mmio_r8(kIfr) & 0x04u) return true;
        }
        return false;
    };
    for (int attempt = 0; attempt < 2; ++attempt) {
        (void)mmio_r8(kSr);
        mmio_w8(kAcr, static_cast<uint8_t>(mmio_r8(kAcr) | 0x10u));
        mmio_w8(kSr, 0x01u);
        mmio_w8(kB, static_cast<uint8_t>(mmio_r8(kB) & ~0x20u));
        bool ok = wait_sr();
        if (ok) {
            mmio_w8(kSr, 0x03u); // CUDA GET_TIME
            mmio_w8(kB, static_cast<uint8_t>(mmio_r8(kB) ^ 0x10u));
            ok = wait_sr();
        }
        mmio_w8(kAcr, static_cast<uint8_t>(mmio_r8(kAcr) & ~0x10u));
        (void)mmio_r8(kSr);
        mmio_w8(kB, static_cast<uint8_t>(mmio_r8(kB) | 0x30u));
        if (!ok || !wait_sr()) return 0;
        (void)mmio_r8(kSr);
        mmio_w8(kB, static_cast<uint8_t>(mmio_r8(kB) & ~0x20u));
        uint8_t r[8]{};
        uint32_t n = 0;
        while (wait_sr()) {
            const uint8_t v = mmio_r8(kSr);
            if (n < sizeof(r)) r[n++] = v;
            if (mmio_r8(kB) & 0x08u) break;
            mmio_w8(kB, static_cast<uint8_t>(mmio_r8(kB) ^ 0x10u));
        }
        mmio_w8(kB, static_cast<uint8_t>(mmio_r8(kB) | 0x30u));
        if (n >= 7 && r[0] == 0x01u && r[2] == 0x03u) {
            const uint32_t t = (static_cast<uint32_t>(r[3]) << 24) | (static_cast<uint32_t>(r[4]) << 16) |
                               (static_cast<uint32_t>(r[5]) << 8) | r[6];
            return t > 2082844800u ? t - 2082844800u : 0;
        }
    }
    return 0;
}

[[noreturn]] void nubus_cuda_cmd(uint8_t cmd) {
    constexpr uintptr_t kB   = kVia1Base + 0x0000u;
    constexpr uintptr_t kSr  = kVia1Base + 0x1400u;
    constexpr uintptr_t kAcr = kVia1Base + 0x1600u;
    constexpr uintptr_t kIfr = kVia1Base + 0x1A00u;
    mmio_w8(kAcr, static_cast<uint8_t>(mmio_r8(kAcr) | 0x10u));
    mmio_w8(kSr, 0x01u);
    mmio_w8(kB, static_cast<uint8_t>(mmio_r8(kB) & ~0x20u));
    for (uint32_t i = 0; i < 400000u && !(mmio_r8(kIfr) & 0x04u); ++i) {}
    mmio_w8(kSr, cmd);
    mmio_w8(kB, static_cast<uint8_t>(mmio_r8(kB) ^ 0x10u));
    for (uint32_t i = 0; i < 400000u && !(mmio_r8(kIfr) & 0x04u); ++i) {}
    mmio_w8(kB, static_cast<uint8_t>(mmio_r8(kB) | 0x30u));
    for (;;) {}
}

hal::BootClock g_clock;
uint64_t rtc_read_epoch() {
    return g_clock.now(nubus_cuda_get_time, timer_now(), static_cast<uint32_t>(g_timebase_hz));
}

// =========================================================================
// Exception Vectors & Hashed Page Table MMU (601 + 603/603e compatible)
// =========================================================================
void flush_icache_range(uintptr_t va, size_t len) {
    for (uintptr_t a = va & ~31u; a < va + len; a += 32u) {
        asm volatile("dcbf 0, %0; sync; icbi 0, %0" : : "r"(a) : "memory");
    }
    asm volatile("sync; isync" ::: "memory");
}

void install_vector(uintptr_t vec_addr, void (*handler)()) {
    const uint32_t addr = reinterpret_cast<uint32_t>(handler) - kPhysMapBase;
    const uintptr_t va = kPhysMapBase + vec_addr;
    auto* dst = reinterpret_cast<volatile uint32_t*>(va);
    dst[0] = 0x7C1043A6u;                            // mtsprg 0, r0
    dst[1] = 0x7C0902A6u;                            // mfctr  r0
    dst[2] = 0x7C1143A6u;                            // mtsprg 1, r0
    dst[3] = 0x3C000000u | ((addr >> 16) & 0xFFFFu); // lis r0, addr@h
    dst[4] = 0x60000000u | (addr & 0xFFFFu);         // ori r0, r0, addr@l
    dst[5] = 0x7C0903A6u;                            // mtctr  r0
    dst[6] = 0x4E800420u;                            // bctr
    flush_icache_range(va, 32u);
}

void install_raw_vector(uintptr_t vec_addr, const uint32_t* start, const uint32_t* end) {
    const size_t words = static_cast<size_t>(end - start);
    const uintptr_t va = kPhysMapBase + vec_addr;
    auto* dst = reinterpret_cast<volatile uint32_t*>(va);
    for (size_t i = 0; i < words; ++i) dst[i] = start[i];
    flush_icache_range(va, words * 4u);
}

void tlb_invalidate_all() {
    // 601 has no tlbia: 128-set tlbie loop works cleanly on 601, 603, 604, 750, and 7400.
    asm volatile("sync" ::: "memory");
    for (uint32_t set = 0; set < 128u; ++set) {
        asm volatile("tlbie %0" : : "r"(kUserVirtBase + set * 4096u) : "memory");
        asm volatile("tlbie %0" : : "r"(kPhysMapBase + set * 4096u) : "memory");
    }
    asm volatile("sync; isync" ::: "memory");
}

uint32_t vsid_of(hal::AspaceId aspace) { return aspace * kVsidMul; }

uint32_t pte_tag(uint32_t vsid, hal::VirtAddr va, bool second) {
    return kPteValid | (vsid << 7) | (second ? kPteSecond : 0u) | ((static_cast<uint32_t>(va) >> 22) & 0x3Fu);
}

uint32_t* pte_group(uint32_t vsid, hal::VirtAddr va, bool second) {
    const uint32_t hash = vsid ^ ((static_cast<uint32_t>(va) >> 12) & 0xFFFFu);
    return g_htab + ((second ? ~hash : hash) & g_pteg_mask) * kPtegWords;
}

uint32_t* find_pte(uint32_t vsid, hal::VirtAddr va) {
    for (bool second = false;; second = true) {
        uint32_t* g = pte_group(vsid, va, second);
        const uint32_t tag = pte_tag(vsid, va, second);
        for (uint32_t i = 0; i < kPtegWords; i += 2) if (g[i] == tag) return &g[i];
        if (second) return nullptr;
    }
}

void htab_insert_kernel(uint32_t va, uint32_t pa, bool uncached) {
    const uint32_t sr = va >> 28;
    const uint32_t vsid = kKernVsidBase + sr;
    const uint32_t wimg = uncached ? 0x20u : 0x00u;
    const uint32_t pte1 = (pa & ~0xFFFu) | (1u << 8) | (1u << 7) | wimg | 0u; // Ks=0, Kp=1, PP=0 -> Supv RW, User none
    for (bool second = false;; second = true) {
        uint32_t* g = pte_group(vsid, va, second);
        for (uint32_t i = 0; i < kPtegWords; i += 2) {
            if (g[i] & kPteValid) continue;
            g[i + 1] = pte1;
            asm volatile("eieio" ::: "memory");
            g[i] = pte_tag(vsid, va, second);
            return;
        }
        if (second) return;
    }
}

void init_mmu(uint32_t htab_pa, uint32_t htab_size) {
    g_htab = reinterpret_cast<uint32_t*>(kPhysMapBase + htab_pa);
    g_pteg_mask = htab_size / (kPtegWords * 4u) - 1u;
    memset(g_htab, 0, htab_size);

    // Initialize Segment Registers SR0..SR15 (Ks=0, Kp=1, VSID = 0x1000 + sr).
    for (uint32_t sr = 0; sr < 16u; ++sr) {
        const uint32_t val = (1u << 29) | (kKernVsidBase + sr);
        asm volatile("mtsrin %0, %1" : : "r"(val), "r"(sr << 28));
    }

    // On PowerPC 601, unified BATs cover the first 24 MiB of RAM; map any extra RAM [24M..ram_size)
    // into kernel SR12 via the HTAB so phys_ptr(pa) = 0xC0000000 + pa covers all RAM!
    if (g_is_601 && g_ram_size > 24u * 1024u * 1024u) {
        for (uint32_t pa = 24u * 1024u * 1024u; pa < g_ram_size; pa += 4096u) {
            htab_insert_kernel(kPhysMapBase + pa, pa, false);
        }
    }

    const uint32_t sdr1 = htab_pa | ((htab_size >> 16) - 1u);
    asm volatile("sync; mtsdr1 %0; isync" : : "r"(sdr1) : "memory");
    tlb_invalidate_all();
}

uintptr_t phys_ptr(hal::PhysAddr pa) {
    return pa < g_ram_size ? (kPhysMapBase + static_cast<uintptr_t>(pa)) : 0u;
}

hal::AspaceId aspace_create() { return g_aspaces.alloc(); }

void aspace_destroy(hal::AspaceId aspace) {
    AspaceRec* rec = g_aspaces.get(aspace);
    if (!rec) return;
    for (uint64_t b = rec->blocks; b && rec->ptes; b &= b - 1u) {
        const uint32_t base = kUserVirtBase + (static_cast<uint32_t>(__builtin_ctzll(b)) << 22);
        for (uint32_t i = 0; i < 1024u && rec->ptes; ++i) {
            uint32_t* pte = find_pte(vsid_of(aspace), base + i * 4096u);
            if (!pte) continue;
            *pte = 0;
            --rec->ptes;
        }
    }
    asm volatile("sync" ::: "memory");
    for (uint32_t set = 0; set < 128u; ++set) {
        asm volatile("tlbie %0" : : "r"(kUserVirtBase + set * 4096u) : "memory");
    }
    asm volatile("sync; isync" ::: "memory");
    g_aspaces.release(aspace);
}

bool aspace_query_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr* out_pa, uint32_t* out_flags) {
    if (!g_aspaces.get(aspace)) return false;
    if ((va & 0xFFF) != 0 || va < kUserVirtBase || va >= kApertureEnd) return false;
    const uint32_t* pte = find_pte(vsid_of(aspace), va);
    if (!pte) return false;
    if (out_pa) *out_pa = static_cast<hal::PhysAddr>(pte[1] & ~0xFFFu);
    if (out_flags) {
        const uint32_t pp = pte[1] & 3u;
        if (pp == 0u) {
            *out_flags = hal::kMapProtNone;
        } else {
            uint32_t fl = hal::kMapRead | hal::kMapExec | (pp == 2u ? hal::kMapWrite : 0u);
            if ((pte[1] & 0x28u) != 0u) fl |= hal::kMapDevice;
            if ((pte[1] & 0x28u) == 0x20u) fl |= hal::kMapWriteCombine;
            *out_flags = fl;
        }
    }
    return true;
}

bool aspace_map_page(hal::AspaceId aspace, hal::VirtAddr va, hal::PhysAddr pa, uint32_t flags) {
    AspaceRec* rec = g_aspaces.get(aspace);
    if (!rec) return false;
    if ((va & 0xFFF) != 0 || (pa & 0xFFF) != 0) return false;
    if (va < kUserVirtBase || va >= kApertureEnd) return false;
    if (va >= kUserVirtBase + kUserVirtSize && flags != 0 && !(flags & hal::kMapDevice)) return false;

    const uint32_t vsid = vsid_of(aspace);
    uint32_t* pte = find_pte(vsid, va);
    if (flags == 0) {
        if (!pte) return true;
        *pte = 0;
        --rec->ptes;
        asm volatile("sync; tlbie %0; sync; isync" : : "r"(va) : "memory");
        return true;
    }

    // PowerPC 601 ignores G bit; I (0x20) marks cache-inhibited MMIO on both 601 and 603.
    const uint32_t wimg = (flags & hal::kMapDevice)
                              ? (g_is_601 || (flags & hal::kMapWriteCombine) ? 0x20u : 0x28u)
                              : 0x00u;
    const uint32_t pp = (flags & hal::kMapProtNone) ? 0u : ((flags & hal::kMapWrite) ? 2u : 3u);
    const uint32_t pte1 = (static_cast<uint32_t>(pa) & ~0xFFFu) | (1u << 8) | (1u << 7) | wimg | pp;

    if (pte) {
        pte[1] = pte1;
        asm volatile("sync; tlbie %0; sync; isync" : : "r"(va) : "memory");
        return true;
    }
    for (bool second = false;; second = true) {
        uint32_t* g = pte_group(vsid, va, second);
        for (uint32_t i = 0; i < kPtegWords; i += 2) {
            if (g[i] & kPteValid) continue;
            g[i + 1] = pte1;
            asm volatile("eieio" ::: "memory");
            g[i] = pte_tag(vsid, va, second);
            asm volatile("sync" ::: "memory");
            rec->blocks |= 1ull << ((static_cast<uint32_t>(va) - kUserVirtBase) >> 22);
            ++rec->ptes;
            return true;
        }
        if (second) return false;
    }
}

hal::AspaceId g_loaded_aspace = 0xFFFFFFFFu;
void aspace_switch(hal::AspaceId aspace) {
    if (g_loaded_aspace == aspace) return;
    g_loaded_aspace = aspace;
    const uint32_t sr1 = (1u << 29) | (g_aspaces.get(aspace) ? vsid_of(aspace) : 0u);
    asm volatile("mtsr 1, %0; isync" : : "r"(sr1) : "memory");
}

inline uintptr_t ppc_phys_ptr(hal::PhysAddr pa) { return kPhysMapBase + static_cast<uintptr_t>(pa); }
void phys_write(hal::PhysAddr pa, const void* src, size_t len) { hal::phys_write_bytes(pa, src, len, ppc_phys_ptr); }
void phys_zero(hal::PhysAddr pa, size_t len) { hal::phys_zero_bytes(pa, len, ppc_phys_ptr); }

void icache_sync(hal::PhysAddr pa, size_t len) {
    const uintptr_t base = kPhysMapBase + static_cast<uintptr_t>(pa);
    const uintptr_t start = base & ~31u, end = base + len;
    for (uintptr_t a = start; a < end; a += 32u) asm volatile("dcbst 0, %0" : : "r"(a) : "memory");
    asm volatile("sync" ::: "memory");
    if (!g_is_601) {
        for (uintptr_t a = start; a < end; a += 32u) asm volatile("icbi 0, %0" : : "r"(a) : "memory");
        asm volatile("sync; isync" ::: "memory");
    }
}

bool translate_user_page(hal::VirtAddr va, bool write, hal::PhysAddr* out_pa) {
    if (!g_aspaces.get(g_loaded_aspace)) return false;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint32_t* pte = find_pte(vsid_of(g_loaded_aspace), va);
    if (!pte) return false;
    const uint32_t pte1 = pte[1];
    if ((pte1 & 0x28u) != 0u) return false; // reject cache-inhibited / guarded device MMIO
    if ((pte1 & 3u) == 0u) return false; // kMapProtNone
    if (write && (pte1 & 3u) != 2u) return false;
    const hal::PhysAddr pa = pte1 & ~0xFFFu;
    if (pa >= g_ram_size) return false;
    *out_pa = pa;
    return true;
}

bool copy_from_user(void* dst, hal::VirtAddr src, size_t len) {
    return hal::user_range_valid(src, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_from_user_pages<4096u>(dst, src, len, translate_user_page, ppc_phys_ptr);
}

bool copy_to_user(hal::VirtAddr dst, const void* src, size_t len) {
    return hal::user_range_valid(dst, len, kUserVirtBase, kUserVirtSize) &&
           hal::copy_to_user_pages<4096u>(dst, src, len, translate_user_page, ppc_phys_ptr);
}

// =========================================================================
// Task Context & Trap Dispatch
// =========================================================================
struct TrapFrame {
    uint32_t r[32];
    uint32_t lr, ctr, cr, xer, srr0, srr1, vector, pad;
};
static_assert(sizeof(TrapFrame) <= sizeof(hal::TaskContext));

TrapFrame* g_current_task = nullptr;
hal::AspaceId g_current_aspace = hal::kInvalidAspace;
hal::TaskContext* g_current_ctx = nullptr;
alignas(16) const uint8_t g_zero_fpu[544]{};

void register_callbacks(const hal::KernelCallbacks* cb) {
    g_callbacks = cb;
    g_aspaces.init(cb, phys_ptr, kMaxAspaces);
}

void task_init_context(hal::TaskContext* ctx, hal::VirtAddr entry, hal::VirtAddr user_sp, hal::Word arg0) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx->storage);
    memset(f, 0, sizeof(*f));
    ctx->fpu_valid = 0;
    ctx->altivec.valid = 0;
    ctx->step = false;
    f->r[1] = static_cast<uint32_t>(user_sp);
    f->r[3] = static_cast<uint32_t>(arg0);
    f->srr0 = static_cast<uint32_t>(entry);
    f->srr1 = 0x0000F030u; // EE | PR | FP | ME | IR | DR
}

constexpr uint32_t kMsrSe = 0x400u;
constexpr hal::RegDesc kCtxRegs[] = {
    {"pc",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, srr0)), 4, hal::RegRole::kPc},
    {"sp",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[1])), 4, hal::RegRole::kSp},
    {"lr",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, lr)),   4, hal::RegRole::kRa},
    {"r0",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[0])), 4, hal::RegRole::kGp},
    {"r2",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[2])), 4, hal::RegRole::kGp},
    {"r3",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[3])), 4, hal::RegRole::kGp},
    {"r4",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[4])), 4, hal::RegRole::kGp},
    {"r5",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[5])), 4, hal::RegRole::kGp},
    {"r6",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[6])), 4, hal::RegRole::kGp},
    {"r7",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[7])), 4, hal::RegRole::kGp},
    {"r8",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[8])), 4, hal::RegRole::kGp},
    {"r9",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[9])), 4, hal::RegRole::kGp},
    {"r10", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[10])), 4, hal::RegRole::kGp},
    {"r11", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[11])), 4, hal::RegRole::kGp},
    {"r12", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[12])), 4, hal::RegRole::kGp},
    {"r13", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[13])), 4, hal::RegRole::kGp},
    {"r14", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[14])), 4, hal::RegRole::kGp},
    {"r15", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[15])), 4, hal::RegRole::kGp},
    {"r16", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[16])), 4, hal::RegRole::kGp},
    {"r17", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[17])), 4, hal::RegRole::kGp},
    {"r18", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[18])), 4, hal::RegRole::kGp},
    {"r19", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[19])), 4, hal::RegRole::kGp},
    {"r20", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[20])), 4, hal::RegRole::kGp},
    {"r21", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[21])), 4, hal::RegRole::kGp},
    {"r22", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[22])), 4, hal::RegRole::kGp},
    {"r23", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[23])), 4, hal::RegRole::kGp},
    {"r24", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[24])), 4, hal::RegRole::kGp},
    {"r25", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[25])), 4, hal::RegRole::kGp},
    {"r26", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[26])), 4, hal::RegRole::kGp},
    {"r27", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[27])), 4, hal::RegRole::kGp},
    {"r28", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[28])), 4, hal::RegRole::kGp},
    {"r29", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[29])), 4, hal::RegRole::kGp},
    {"r30", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[30])), 4, hal::RegRole::kGp},
    {"r31", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, r[31])), 4, hal::RegRole::kGp},
    {"ctr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, ctr)),  4, hal::RegRole::kGp},
    {"cr",  static_cast<uint16_t>(__builtin_offsetof(TrapFrame, cr)),   4, hal::RegRole::kStatus},
    {"xer", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, xer)),  4, hal::RegRole::kStatus},
    {"msr", static_cast<uint16_t>(__builtin_offsetof(TrapFrame, srr1)), 4, hal::RegRole::kStatus, 0},
};

bool ctx_reg(const hal::TaskContext* ctx, uint32_t idx, hal::CtxReg& out) {
    return hal::ctx_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, out);
}
bool ctx_set_reg(hal::TaskContext* ctx, uint32_t idx, hal::Word value) {
    return hal::ctx_set_reg_from_table(kCtxRegs, sizeof(kCtxRegs) / sizeof(kCtxRegs[0]), ctx, idx, value);
}
void ctx_set_step(hal::TaskContext* ctx, bool on) {
    auto* f = reinterpret_cast<TrapFrame*>(ctx);
    f->srr1 = on ? f->srr1 | kMsrSe : f->srr1 & ~kMsrSe;
    ctx->step = on;
}
hal::Word ctx_get_retval(const hal::TaskContext* ctx) { return reinterpret_cast<const TrapFrame*>(ctx)->r[3]; }
void ctx_set_retval(hal::TaskContext* ctx, hal::Word v) { reinterpret_cast<TrapFrame*>(ctx)->r[3] = v; }
void ctx_store(hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    hal::ppc::fpu_save(ctx->fpu);
    ctx->fpu_valid = 1;
}
void ctx_load(const hal::TaskContext* ctx) {
    if (!ctx || g_current_ctx != ctx) return;
    hal::ppc::fpu_restore(ctx->fpu_valid ? ctx->fpu : g_zero_fpu);
}
void ctx_set_tls(hal::TaskContext* ctx, hal::Word tls) { reinterpret_cast<TrapFrame*>(ctx->storage)->r[2] = tls; }
hal::Word ctx_get_tls(const hal::TaskContext* ctx) { return reinterpret_cast<const TrapFrame*>(ctx->storage)->r[2]; }
void task_grant_io(hal::TaskContext*) {}

void task_set_current(hal::TaskContext* ctx, hal::AspaceId aspace) {
    const bool changed = g_current_ctx != ctx;
    if (changed) ctx_store(g_current_ctx);
    g_current_ctx = ctx;
    if (changed) ctx_load(ctx);
    g_current_task = ctx ? reinterpret_cast<TrapFrame*>(ctx->storage) : nullptr;
    g_current_aspace = aspace;
    aspace_switch(aspace);
}

[[noreturn]] void task_run_current() {
    aspace_switch(g_current_aspace);
    hal_enter_user_mode_asm(g_current_task->srr0, g_current_task->r[1], g_current_task->r[3], g_current_task->srr1);
}

uint32_t pci_read32(uint8_t, uint8_t, uint8_t, uint16_t) { return 0xFFFFFFFFu; }
void pci_write32(uint8_t, uint8_t, uint8_t, uint16_t, uint32_t) {}
hal::CpuId current_cpu_id() { return 0; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "single CPU platform"; }
void ipi_send(hal::CpuId) {}
[[noreturn]] void halt() { for (;;) {} }
[[noreturn]] void cpu_idle() { halt(); }
[[noreturn]] void shutdown() { nubus_cuda_cmd(0x0Au); }
[[noreturn]] void reboot()   { nubus_cuda_cmd(0x11u); }

constexpr uint32_t kMsrPow = 1u << 18;
constexpr uint32_t kMsrEe  = 1u << 15;

void wait_for_interrupt() {
    uint32_t msr = 0, trap_top = 0;
    asm volatile("mfmsr %0" : "=r"(msr));
    const uint32_t wake_msr = msr | kMsrEe;
    const uint32_t mask_msr = msr & ~(kMsrPow | kMsrEe);
    asm volatile("mfsprg %0, 2; mtsprg 2, 1; sync; mtmsr %1; isync; nop; nop; mtmsr %2; isync; mtsprg 2, %0"
                 : "=&r"(trap_top) : "r"(wake_msr), "r"(mask_msr) : "memory");
}

void print_hex(uint32_t v) {
    static constexpr char hex[] = "0123456789abcdef";
    for (int s = 28; s >= 0; s -= 4) console_putc(hex[(v >> s) & 0xFu]);
}

void add_pdev(uint32_t phys, uint32_t size, uint32_t irq, uint32_t kind, uint16_t clk_khz, const char* compat) {
    if (g_platform_dev_count >= 8u) return;
    hal::PlatformDevice dev{};
    dev.phys = phys;
    dev.size = size;
    dev.irq = irq;
    dev.kind = kind;
    dev.clock_khz = clk_khz;
    for (size_t i = 0; i + 1 < sizeof(dev.compat) && compat[i]; ++i) dev.compat[i] = compat[i];
    g_platform_devs[g_platform_dev_count++] = dev;
}

uint32_t probe_ram_size(uint32_t max_bytes) {
    // Non-destructive alias/presence probe in 4 MiB steps above the kernel.
    const uint32_t start = ((reinterpret_cast<uint32_t>(_kernel_end) - kPhysMapBase) + 0x3FFFFFu) & ~0x3FFFFFu;
    auto* p0 = reinterpret_cast<volatile uint32_t*>(kPhysMapBase + start);
    const uint32_t saved0 = *p0;
    *p0 = 0xA55A1234u;
    asm volatile("sync" ::: "memory");
    uint32_t detected = start + 0x400000u;
    for (uint32_t off = start + 0x400000u; off < max_bytes; off += 0x400000u) {
        auto* p = reinterpret_cast<volatile uint32_t*>(kPhysMapBase + off);
        const uint32_t saved = *p;
        *p = 0x5AA50000u | (off >> 20);
        asm volatile("sync" ::: "memory");
        const uint32_t rd = *p;
        const uint32_t rd0 = *p0;
        *p = saved;
        if (rd != (0x5AA50000u | (off >> 20)) || rd0 != 0xA55A1234u) break;
        detected = off + 0x400000u;
    }
    *p0 = saved0;
    return detected;
}

const char* model_name() {
    switch (g_model) {
    case NubusModel::kPdm:      return "nubus-pdm";
    case NubusModel::kPerforma: return "nubus-performa";
    case NubusModel::kM2:       return "nubus-m2";
    }
    return "nubus";
}

} // namespace

extern "C" void hal_trap_handler(TrapFrame* frame) {
    const bool from_user = (frame->srr1 & (1u << 14)) != 0u;
    if (from_user && g_current_task) *g_current_task = *frame;
    TrapFrame* caller = from_user ? g_current_task : nullptr;

    if (frame->vector == 0x500u) { // External Interrupt (AMIC / Capella / M2 PIC)
        if (!from_user) frame->srr1 &= ~(kMsrPow | kMsrEe);
        pic_dispatch();
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (frame->vector == 0x900u) { // Decrementer timer interrupt
        if (!from_user) frame->srr1 &= ~(kMsrPow | kMsrEe);
        // Sample SCC RR0 RX-available bit without consuming data (same as mac99).
        if (g_callbacks && g_callbacks->on_irq && (mmio_r8(scc_ctrl()) & 1u)) {
            g_callbacks->on_irq(g_console_irq);
        }
        if (g_callbacks && g_callbacks->on_timer_tick) g_callbacks->on_timer_tick();
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (frame->vector == 0xC00u) { // System Call (sc)
        if (g_callbacks && g_callbacks->on_syscall) {
            const intptr_t res = g_callbacks->on_syscall(frame->r[0], frame->r[3], frame->r[4], frame->r[5]);
            if (caller && g_current_task == caller) caller->r[3] = static_cast<uint32_t>(res);
            else if (!caller) frame->r[3] = static_cast<uint32_t>(res);
        } else if (caller && g_current_task == caller) {
            caller->r[3] = static_cast<uint32_t>(-1);
        }
        if (from_user && g_current_task) *frame = *g_current_task;
        return;
    }

    if (!from_user) {
        uint32_t dar = 0, dsisr = 0;
        asm volatile("mfdar %0; mfdsisr %1" : "=r"(dar), "=r"(dsisr));
        console_write("[nubus] KERNEL TRAP vec=0x", 26);
        print_hex(frame->vector);
        console_write(" pc=0x", 6);
        print_hex(frame->srr0);
        console_write(" msr=0x", 7);
        print_hex(frame->srr1);
        console_write(" dar=0x", 7);
        print_hex(dar);
        console_write(" dsisr=0x", 9);
        print_hex(dsisr);
        console_putc('\n');
        halt();
    }

    const bool step = frame->vector == 0xD00u;
    const bool brk = frame->vector == 0x700u && (frame->srr1 & 0x20000u) != 0u;
    if ((step || brk) && caller && g_callbacks &&
        g_callbacks->on_debug_trap(step ? hal::DebugTrap::kStep : hal::DebugTrap::kBreakpoint)) {
        *frame = *g_current_task;
        return;
    }

    uint32_t dar = 0;
    asm volatile("mfdar %0" : "=r"(dar));
    if (g_callbacks && g_callbacks->on_user_fault) {
        g_callbacks->on_user_fault(frame->vector, frame->srr0, dar);
        if (g_current_task) {
            *frame = *g_current_task;
            return;
        }
    }
    halt();
}

extern "C" [[noreturn]] void hal_main(uint32_t boot_magic, uint32_t boot_arg) {
    uint32_t pvr = 0;
    asm volatile("mfspr %0, 287" : "=r"(pvr));
    g_is_601 = ((pvr >> 16) == 1u);

    // Detect NuBus family (PDM 601, Performa 5200/6200, or M2 PowerBook).
    g_cmdline[0] = '\0';
    const BootxInfos* bx = nullptr;
    if (boot_magic == kBootxMagic && boot_arg != 0u) {
        bx = reinterpret_cast<const BootxInfos*>(kPhysMapBase + (boot_arg & 0x0FFFFFFFu));
        if (bx->architecture & kBootArchNubusPerforma) g_model = NubusModel::kPerforma;
        else if (bx->architecture & kBootArchNubusPowerbook) g_model = NubusModel::kM2;
        else g_model = NubusModel::kPdm;
        if (bx->kernelParamsOffset) {
            const char* cmd = reinterpret_cast<const char*>(bx) + bx->kernelParamsOffset;
            size_t i = 0;
            while (i + 1 < sizeof(g_cmdline) && cmd[i]) { g_cmdline[i] = cmd[i]; ++i; }
            g_cmdline[i] = '\0';
        }
        if (bx->dispDeviceBase && bx->dispDeviceRect[2] > bx->dispDeviceRect[0] &&
            bx->dispDeviceRect[3] > bx->dispDeviceRect[1]) {
            g_fb_phys  = bx->dispDeviceBase;
            g_fb_w     = bx->dispDeviceRect[2] - bx->dispDeviceRect[0];
            g_fb_h     = bx->dispDeviceRect[3] - bx->dispDeviceRect[1];
            g_fb_pitch = bx->dispDeviceRowBytes;
            g_fb_bpp   = bx->dispDeviceDepth;
        }
    } else if (g_is_601) {
        g_model = NubusModel::kPdm;
    } else {
        // Distinguish Performa 5200/6200 (Capella + F108 SCC at 0x50F0C020) from M2 PowerBook (SCC at 0x50F04000).
        const uint8_t cap_ipl = mmio_r8(kCapellaTop + 0x27u);
        if (cap_ipl != 0x00u && cap_ipl != 0xFFu) g_model = NubusModel::kPerforma;
        else {
            // Probe F108 SCC WR12/RR12 register readback.
            mmio_w8(kPfmSccBase + 2u, 12u);
            mmio_w8(kPfmSccBase + 2u, 0x5Au);
            mmio_w8(kPfmSccBase + 2u, 12u);
            g_model = (mmio_r8(kPfmSccBase + 2u) == 0x5Au) ? NubusModel::kPerforma : NubusModel::kM2;
        }
    }

    g_scc_base = (g_model == NubusModel::kPerforma) ? kPfmSccBase : kPdmSccBase;
    g_console_irq = (g_model == NubusModel::kPdm) ? 2u : 4u;

    // Initialize Z85C30 SCC Channel A early console immediately so we have serial logs!
    scc_init();

    // Store physical kernel trap stack in SPRG2 (used in real mode by hal_trap_common).
    const uint32_t trap_sp = reinterpret_cast<uint32_t>(_trap_stack_top) - kPhysMapBase;
    asm volatile("mtsprg 2, %0" : : "r"(trap_sp));

    // Install exception vectors at physical 0x00000X00.
    install_vector(0x200, hal_vec_prog);
    install_vector(0x300, hal_vec_dsi);
    install_vector(0x400, hal_vec_isi);
    install_vector(0x500, hal_vec_ext);
    install_vector(0x600, hal_vec_prog);
    install_vector(0x700, hal_vec_prog);
    install_vector(0x800, hal_vec_prog);
    install_vector(0x900, hal_vec_dec);
    install_vector(0xC00, hal_vec_sc);
    install_vector(0xD00, hal_vec_trace);
    if (!g_is_601) {
        // Select 603/603e DOZE mode (HID0.DOZE) so MSR[POW] keeps decrementer running.
        uint32_t hid0 = 0;
        asm volatile("mfspr %0, 1008" : "=r"(hid0));
        hid0 = (hid0 & ~(3u << 21)) | (1u << 23);
        asm volatile("sync; mtspr 1008, %0; isync" : : "r"(hid0) : "memory");
        // PowerPC 603/603e software-managed TLB miss vectors.
        install_raw_vector(0x1000, hal_603_itlb_miss, hal_603_itlb_miss_end);
        install_raw_vector(0x1100, hal_603_dlb_miss, hal_603_dlb_miss_end);
        install_raw_vector(0x1200, hal_603_dsb_miss, hal_603_dsb_miss_end);
    }

    // Initialize AMIC / Capella / M2 interrupt controller.
    pic_init();

    // Determine timebase frequency: 601 RTC counts nanoseconds (1 GHz); 603 calibrated via VIA1 Timer 1.
    g_timebase_hz = g_is_601 ? 1'000'000'000ULL : calibrate_via_timebase();

    // Determine RAM size & usable regions (from BootX map or probe).
    const uint32_t kern_end_pa = (reinterpret_cast<uint32_t>(_kernel_end) - kPhysMapBase + 4095u) & ~4095u;
    if (bx && bx->physMemoryMapSize > 0u) {
        uint32_t top = 0;
        for (uint32_t i = 0; i < bx->physMemoryMapSize && i < 26u; ++i) {
            const uint32_t e = bx->physMemoryMap[i].physAddr + bx->physMemoryMap[i].size;
            if (bx->physMemoryMap[i].size && e > top) top = e;
        }
        g_ram_size = (top >= 16u * 1024u * 1024u) ? top : (24u * 1024u * 1024u);
    } else {
        // BAT0..2 map 24 MiB on 601 and 128 MiB on 603; probe within initial BAT window safely.
        g_ram_size = probe_ram_size(g_is_601 ? (24u * 1024u * 1024u) : (128u * 1024u * 1024u));
    }
    // Cap to 24 MiB on 601 unless higher banks are present and mapped.
    const uint32_t htab_size = 256u * 1024u; // 32768 PTEs (256 KiB aligned)
    const uint32_t htab_pa = (g_is_601 ? (24u * 1024u * 1024u) : g_ram_size) - htab_size;
    if (g_is_601 && g_ram_size > 24u * 1024u * 1024u) {
        g_ram_size = 24u * 1024u * 1024u;
    }

    init_mmu(htab_pa, htab_size);

    g_mem_region_count = 0;
    if (htab_pa > kern_end_pa) {
        g_mem_regions[g_mem_region_count++] = hal::MemRegion{
            .base = kern_end_pa,
            .size = htab_pa - kern_end_pa,
            .kind = hal::kMemUsable,
            .reserved = 0,
        };
    }

    // Register NuBus platform devices (from René Rebe's nubus-{pdm,performa,m2}.dts).
    g_platform_dev_count = 0;
    if (g_model == NubusModel::kPdm) {
        add_pdev(0x50F10000u, 0x1000u, 19u, abi::kPlatformPdmEsp, 20000u, "apple,amic-esp");
        add_pdev(0x50F11000u, 0x1000u, 22u, abi::kPlatformPdmEsp, 40000u, "apple,amic-esp");
        add_pdev(0x50F0A000u, 0x1000u, 3u,  abi::kPlatformPdmMace, 0u,   "apple,amic-mace");
        add_pdev(0x00100000u, 0x100000u, 0u, abi::kPlatformPdmFb, 0u,    "apple,pdm-ariel2");
    } else if (g_model == NubusModel::kPerforma) {
        add_pdev(0x50F10000u, 0x1000u, 19u, abi::kPlatformPerformaEsp, 16500u, "apple,performa-esp");
        add_pdev(0x50F1A000u, 0x1000u, 28u, abi::kPlatformF108Ata, 0u,         "apple,f108-ata");
        add_pdev(0xF9000000u, 0x100000u, 0u, abi::kPlatformValkyrieFb, 0u,     "apple,valkyrie");
    } else {
        add_pdev(0x50F10000u, 0x2000u, 19u, abi::kPlatformM2Scsi, 0u,   "apple,m2-ncr5380");
        add_pdev(0x50F1A000u, 0x1000u, 33u, abi::kPlatformF108Ata, 0u,  "apple,baboon-ata");
    }

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
        .clock_source = []() -> const char* { return g_is_601 ? "ppc601-rtc" : "ppc603-tb"; },
        .timer_set_next = timer_set_next,
        .rtc_read_epoch = rtc_read_epoch,
        .register_callbacks = register_callbacks,
        .irq_enable = irq_enable,
        .aspace_create = aspace_create,
        .aspace_destroy = aspace_destroy,
        .aspace_map_page = aspace_map_page,
        .aspace_switch = aspace_switch,
        .phys_write = phys_write,
        .phys_zero = phys_zero,
        .icache_sync = icache_sync,
        .copy_from_user = copy_from_user,
        .copy_to_user = copy_to_user,
        .task_init_context = task_init_context,
        .ctx_get_retval = ctx_get_retval,
        .ctx_set_retval = ctx_set_retval,
        .ctx_set_tls = ctx_set_tls,
        .ctx_get_tls = ctx_get_tls,
        .ctx_store = ctx_store,
        .ctx_load = ctx_load,
        .ctx_reg = ctx_reg,
        .ctx_set_reg = ctx_set_reg,
        .ctx_set_step = ctx_set_step,
        .task_grant_io = task_grant_io,
        .task_set_current = task_set_current,
        .task_run_current = task_run_current,
        .pci_read32 = pci_read32,
        .pci_write32 = pci_write32,
        .cpu_id = current_cpu_id,
        .cpu_start = cpu_start,
        .ipi_send = ipi_send,
        .cpu_idle = cpu_idle,
        .halt = halt,
        .shutdown = shutdown,
        .reboot = reboot,
        .aspace_query_page = aspace_query_page,
        .rtc_unix_secs = rtc_read_epoch,
        .wait_for_interrupt = wait_for_interrupt,
    };

    const hal::BootInfo boot{
        .abi_version = hal::kAbiVersion,
        .word_bits = 32,
        .boot_cpu_id = 0,
        .page_size = 4096,
        .platform_blob = 0,
        .timer_freq_hz = g_timebase_hz,
        .user_vbase = kUserVirtBase,
        .user_vsize = kUserVirtSize,
        .mem_regions = g_mem_regions,
        .mem_region_count = g_mem_region_count,
        .modules = g_boot_modules,
        .module_count = mod_count,
        .cpu_count = 1,
        .idle_ticks = true,
        .console_kind = abi::kConsoleZ8530Stride4,
        .console_io_port = 0,
        .console_irq = g_console_irq,
        .reserved_pad = 0,
        .console_phys = scc_ctrl(),
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "ppc",
        .platform_name = model_name(),
        .fb_phys = g_fb_phys,
        .fb_width = g_fb_w,
        .fb_height = g_fb_h,
        .fb_pitch = g_fb_pitch,
        .fb_bpp = g_fb_bpp,
        .dev_vbase = kUserVirtBase + kUserVirtSize,
        .dev_vsize = kDevAperture,
        .call_frame = 8,
        .phys_map_base = kPhysMapBase,
        .cmdline = g_cmdline[0] ? g_cmdline : nullptr,
        .platform_devices = g_platform_dev_count ? g_platform_devs : nullptr,
        .platform_device_count = g_platform_dev_count,
    };

    kern_main(ops, boot);
}
