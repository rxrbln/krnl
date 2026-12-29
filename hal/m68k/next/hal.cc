// NeXT Computer (68030), NeXTcube, NeXTstation, Color, and Turbo (68040) HAL
// Reuses René Rebe's Linux m68k NeXT hardware definitions, quiesce, IRQ, timer, and RTC logic.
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
[[noreturn]] void next_rom_reset_asm(uint32_t rom_base, uint32_t is_040);
}

namespace {

// NeXT physical memory & I/O layout (from arch/m68k/include/asm/next.h)
constexpr uint32_t kNextRamBase      = 0x04000000u;
constexpr uint32_t kNextIoBase       = 0x02000000u;
constexpr uint32_t kNextIoSize       = 0x00400000u;
constexpr uint32_t kNextBmapOffset   = 0x00100000u;

constexpr uint32_t kNextMonoVram     = 0x0B000000u;
constexpr uint32_t kNextColorVram    = 0x2C000000u;
constexpr uint32_t kNextTurboVram    = 0x0C000000u;
constexpr uint32_t kNextVramSize     = 0x00200000u;

// System registers relative to kNextIoBase
constexpr uint32_t kRegIntrStat      = 0x00007000u;
constexpr uint32_t kRegIntrMask      = 0x00007800u;
constexpr uint32_t kRegScr1          = 0x0000C000u;
constexpr uint32_t kRegScr2          = 0x0000D000u;
constexpr uint32_t kRegTmcScr1       = 0x00200000u;
constexpr uint32_t kRegTmcVideo      = 0x00200080u;
constexpr uint32_t kRegTmcAdbMask    = 0x00208008u;

// Devices relative to 68030 I/O window or 68040 BMAP window
constexpr uint32_t kDevEnet          = 0x00006000u;
constexpr uint32_t kDevEsp           = 0x00014000u;
constexpr uint32_t kDevTimer         = 0x00016000u;
constexpr uint32_t kDevTimerCsr      = 0x00016004u;
constexpr uint32_t kDevScc           = 0x00018000u;
constexpr uint32_t kDevSccClk        = 0x00018004u;
constexpr uint32_t kDevC16Cmd        = 0x00018180u;
constexpr uint32_t kDevEventc        = 0x0001A000u;

// Machine types (from uapi/asm/bootinfo-next.h)
constexpr uint32_t kMachCube030      = 0u;
constexpr uint32_t kMachStation      = 1u;
constexpr uint32_t kMachCube         = 2u;
constexpr uint32_t kMachColor        = 3u;
constexpr uint32_t kMachTurbo        = 4u;
constexpr uint32_t kMachTurboColor   = 5u;
constexpr uint32_t kMachCubeTurbo    = 8u;

// NeXT IRQ bit numbers (0..31 in INTRSTAT/INTRMASK; krnl IRQ id = bit + 1)
constexpr uint32_t kIrqBitScsi       = 12u;
constexpr uint32_t kIrqBitScc        = 17u;
constexpr uint32_t kIrqBitEnetRxDma  = 27u;
constexpr uint32_t kIrqBitTimer      = 29u;

// Autovector (IPL 1..7) -> INTRSTAT bitmask (from arch/m68k/next/ints.c)
constexpr uint32_t kNextLevelMask[8] = {
    0x00000000u,
    0x00000001u, // IPL 1
    0x00000002u, // IPL 2
    0x00003FFCu, // IPL 3 (KBD, ENET_RX/TX, SCSI, etc.)
    0x00004000u, // IPL 4
    0x00038000u, // IPL 5 (SCC = bit 17)
    0x3FFC0000u, // IPL 6 (DMA + Timer = bit 29)
    0xC0000000u, // IPL 7 (NMI)
};

// Integrated DMA channel CSR offsets (from arch/m68k/include/asm/nextdma.h)
constexpr uint32_t kDmaCsrReset      = 0x00100000u;
constexpr uint32_t kDmaCsrClrComp    = 0x00080000u;
constexpr uint32_t kDmaCsrInitBuf    = 0x00200000u;
constexpr uint32_t kDmaCsrInitTurbo  = 0x00800000u;

// RTC SCR2 bit-bang constants (from arch/m68k/next/rtc.c & nextrtc.h)
constexpr uint32_t kScr2Rtc          = kRegScr2 + 2u;
constexpr uint8_t  kScr2RtData       = 0x04u;
constexpr uint8_t  kScr2RtClk        = 0x02u;
constexpr uint8_t  kScr2RtCe         = 0x01u;
constexpr uint8_t  kRtcStatus        = 0x30u;
constexpr uint8_t  kRtcStatusNew     = 0x80u;
constexpr uint8_t  kRtcPowerDown     = 0x40u;

constexpr uint64_t kTimerFreqHz      = 1'000'000ULL; // 1 MHz event counter & hardclock

uint32_t g_machine = kMachCube;
uint32_t g_bmap = kNextBmapOffset;
bool g_is_040 = true;
bool g_is_turbo = false;
bool g_is_color = false;
bool g_scc_irq_armed = false;
uint32_t g_irq_enabled = 0;

// 20-bit 1 MHz free-running event counter wrap accumulator
uint64_t g_eventc_hi = 0;
uint32_t g_eventc_last = 0;
bool g_eventc_init = false;

hal::MemRegion g_mem_regions[4];
uint32_t g_mem_region_count = 0;
hal::BootModule g_boot_modules[hal::kMaxBootModules];
hal::PlatformDevice g_platform_devs[4];
uint32_t g_platform_dev_count = 0;
char g_cmdline[256];
uint8_t g_ethaddr[6] = {0x00, 0x00, 0x0F, 0x00, 0x00, 0x01};

inline uint32_t next_io_pa(uint32_t off) { return kNextIoBase + off; }
inline uint32_t next_dev_pa(uint32_t off) { return kNextIoBase + g_bmap + off; }
inline uint32_t next_vram_base() {
    if (g_is_turbo) return kNextTurboVram;
    return g_is_color ? kNextColorVram : kNextMonoVram;
}

inline uint8_t mmio_r8(uint32_t pa) {
    return *reinterpret_cast<const volatile uint8_t*>(pa);
}
inline void mmio_w8(uint32_t pa, uint8_t v) {
    *reinterpret_cast<volatile uint8_t*>(pa) = v;
}
inline uint32_t mmio_r32(uint32_t pa) {
    return *reinterpret_cast<const volatile uint32_t*>(pa);
}
inline void mmio_w32(uint32_t pa, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(pa) = v;
}

void udelay_busy(uint32_t us) {
    // Use the 20-bit 1 MHz event counter when running, with a safety iteration bound.
    const uint32_t start = mmio_r32(next_dev_pa(kDevEventc)) & 0xFFFFFu;
    for (uint32_t spin = 0; spin < us * 64u + 128u; ++spin) {
        const uint32_t now = mmio_r32(next_dev_pa(kDevEventc)) & 0xFFFFFu;
        const uint32_t diff = (now - start) & 0xFFFFFu;
        if (diff >= us) break;
    }
}

bool next_is_mmio(uint32_t pa) {
    if (pa >= kNextIoBase && pa < kNextIoBase + kNextIoSize) return true;
    if (pa >= kNextMonoVram && pa < kNextMonoVram + kNextVramSize) return true;
    if (pa >= kNextTurboVram && pa < kNextTurboVram + kNextVramSize) return true;
    if (pa >= kNextColorVram && pa < kNextColorVram + kNextVramSize) return true;
    return false;
}

// =========================================================================
// Z8530 SCC Channel A (3.6864 MHz PCLK, ctrl = dev(0x18000)+1, data = +3)
// =========================================================================
inline uint32_t scc_a_ctrl() { return next_dev_pa(kDevScc) + 1u; }
inline uint32_t scc_a_data() { return next_dev_pa(kDevScc) + 3u; }

void scc_wr(uint8_t reg, uint8_t val) {
    mmio_w8(scc_a_ctrl(), reg);
    mmio_w8(scc_a_ctrl(), val);
}

void scc_init() {
    // Select 3.6864 MHz oscillator for PCLK and BRG (from next/config.c).
    mmio_w8(next_dev_pa(kDevSccClk), 0u);
    (void)mmio_r8(scc_a_ctrl());
    scc_wr(9u, 0x80u);  // Channel A reset
    for (int i = 0; i < 64; ++i) asm volatile("nop");
    scc_wr(4u, 0x44u);  // x16 clock, 1 stop bit, no parity
    scc_wr(3u, 0xC0u);  // Rx 8 bits/char (disabled until BRG ready)
    scc_wr(5u, 0xE2u);  // DTR, Tx 8 bits/char, RTS
    scc_wr(11u, 0x50u); // Rx & Tx clocks from BRG
    // 9600 baud from 3.6864 MHz PCLK: TC = 3686400 / (2 * 16 * 9600) - 2 = 10
    scc_wr(12u, 10u);
    scc_wr(13u, 0u);
    scc_wr(14u, 0x03u); // BRG source = PCLK, BRG enable
    scc_wr(3u, 0xC1u);  // Rx enable
    scc_wr(5u, 0xEAu);  // Tx enable
    scc_wr(1u, 0x00u);  // Interrupts off until irq_enable
    scc_wr(9u, 0x00u);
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
// NeXT DMA & Device Quiesce (from arch/m68k/next/config.c)
// =========================================================================
void next_dma_reset(uint32_t chan) {
    const uint32_t initbuf = g_is_turbo ? kDmaCsrInitTurbo : kDmaCsrInitBuf;
    mmio_w32(next_io_pa(chan), kDmaCsrReset | kDmaCsrClrComp | initbuf);
    mmio_w32(next_io_pa(chan), 0u);
}

void next_quiesce() {
    static constexpr uint32_t kChans[] = {
        0x010u, // SCSI
        0x040u, // SOUND_OUT
        0x050u, // DISK (non-turbo only)
        0x080u, // SOUND_IN
        0x090u, // PRINTER
        0x0D0u, // DSP
        0x110u, // ENET_TX
        0x150u, // ENET_RX
    };
    mmio_w8(next_dev_pa(kDevEnet) + 6u, 0x80u); // ENET_RESET_ON
    for (uint32_t ch : kChans) {
        if (ch != 0x050u || !g_is_turbo) next_dma_reset(ch);
    }
    if (!g_is_turbo) {
        next_dma_reset(0x1C0u); // R2M
        next_dma_reset(0x1D0u); // M2R
    }
    mmio_w8(next_dev_pa(kDevEsp) + 0x20u, 0x80u); // ESP_CTRL_CLK20
    mmio_w8(next_dev_pa(kDevEsp) + 3u, 0x02u);    // ESP_CMD_RESET
    mmio_w8(next_dev_pa(kDevEnet) + 1u, 0u);      // ENET_TXMASK = 0
    mmio_w8(next_dev_pa(kDevEnet) + 3u, 0u);      // ENET_RXMASK = 0
    if (g_is_turbo) {
        mmio_w8(next_io_pa(kRegTmcVideo), 0x05u); // TMC_VI_ENABLE | TMC_VI_CLEAR
        mmio_w32(next_io_pa(kRegTmcAdbMask), 0u);
    } else if (g_is_color) {
        mmio_w8(next_dev_pa(kDevC16Cmd), 0x05u);  // C16_UNBLANK | C16_CLEAR_INT
    }
}

// =========================================================================
// NeXT Timer (hardclock IRQ 29) + 20-bit 1 MHz Event Counter
// =========================================================================
uint64_t timer_now() {
    const uint32_t cur = mmio_r32(next_dev_pa(kDevEventc)) & 0xFFFFFu;
    if (!g_eventc_init) {
        g_eventc_last = cur;
        g_eventc_init = true;
    } else if (cur < g_eventc_last) {
        g_eventc_hi += (1ULL << 20);
        g_eventc_last = cur;
    } else {
        g_eventc_last = cur;
    }
    return g_eventc_hi + cur;
}

void timer_set_next(uint64_t deadline_ticks) {
    const uint64_t now = timer_now();
    const uint64_t delta = (deadline_ticks > now) ? (deadline_ticks - now) : 1ULL;
    uint32_t us = (delta > 60000ULL) ? 60000u : static_cast<uint32_t>(delta);
    if (us < 500u) us = 500u;
    const uint32_t timer = next_dev_pa(kDevTimer);
    mmio_w8(next_dev_pa(kDevTimerCsr), 0u);
    mmio_w8(timer, static_cast<uint8_t>(us >> 8));
    mmio_w8(timer + 1u, static_cast<uint8_t>(us & 0xFFu));
    mmio_w8(next_dev_pa(kDevTimerCsr), 0xC0u); // TIMER_ENABLE | TIMER_LATCH
    g_irq_enabled |= (1u << kIrqBitTimer);
    mmio_w32(next_io_pa(kRegIntrMask), g_irq_enabled);
}

// =========================================================================
// NeXT Interrupt Controller (INTRSTAT / INTRMASK, autovectors 25..31)
// =========================================================================
bool irq_enable(hal::IrqId irq) {
    if (irq == 0u || irq > 32u) return false;
    const uint32_t bit = irq - 1u;
    g_irq_enabled |= (1u << bit);
    mmio_w32(next_io_pa(kRegIntrMask), g_irq_enabled);
    if (bit == kIrqBitScc) {
        g_scc_irq_armed = true;
        // Enable Rx interrupt on all characters & MIE|NV on Z8530 Channel A (autovector IPL 5).
        scc_wr(1u, 0x10u);
        scc_wr(9u, 0x0Au);
    }
    return true;
}

void next_handle_irq(uint32_t vec) {
    // Keep 20-bit event counter wrap tracked even on frequent IRQs.
    (void)timer_now();
    if (vec < 25u || vec > 31u) return;
    const uint32_t level = vec - 24u;
    uint32_t pending = mmio_r32(next_io_pa(kRegIntrStat)) & kNextLevelMask[level] & g_irq_enabled;
    while (pending) {
        const uint32_t bit = 31u - static_cast<uint32_t>(__builtin_clz(pending));
        pending &= ~(1u << bit);
        if (bit == kIrqBitTimer) {
            (void)mmio_r8(next_dev_pa(kDevTimerCsr)); // Read CSR acknowledges timer IRQ
            if (g_scc_irq_armed) {
                if ((mmio_r8(scc_a_ctrl()) & 0x01u) != 0u) {
                    if (m68k::g_callbacks && m68k::g_callbacks->on_irq) {
                        m68k::g_callbacks->on_irq(kIrqBitScc + 1u);
                    }
                } else {
                    scc_wr(1u, 0x10u);
                }
            }
            if (m68k::g_callbacks && m68k::g_callbacks->on_timer_tick) {
                m68k::g_callbacks->on_timer_tick();
            }
        } else if (bit == kIrqBitScc) {
            // Temporarily mask SCC Rx interrupt until cons-srv drains RDR.
            scc_wr(1u, 0x00u);
            scc_wr(0u, 0x38u);
            if (m68k::g_callbacks && m68k::g_callbacks->on_irq) {
                m68k::g_callbacks->on_irq(bit + 1u);
            }
        } else {
            if (m68k::g_callbacks && m68k::g_callbacks->on_irq) {
                m68k::g_callbacks->on_irq(bit + 1u);
            }
        }
    }
}

// =========================================================================
// NeXT RTC (MC68HC68T1 + MCCS1850) & Soft Power Off (from arch/m68k/next/rtc.c)
// =========================================================================
void rtc_clock_bit(uint8_t base, uint8_t bit) {
    const uint32_t p = next_io_pa(kScr2Rtc);
    mmio_w8(p, static_cast<uint8_t>(base | bit));
    udelay_busy(1u);
    mmio_w8(p, static_cast<uint8_t>(base | bit | kScr2RtClk));
    udelay_busy(1u);
    mmio_w8(p, static_cast<uint8_t>(base | bit));
    udelay_busy(1u);
}

uint8_t rtc_begin() {
    const uint32_t p = next_io_pa(kScr2Rtc);
    uint8_t base = static_cast<uint8_t>(mmio_r8(p) & ~(kScr2RtData | kScr2RtClk | kScr2RtCe));
    mmio_w8(p, base);
    udelay_busy(1u);
    base |= kScr2RtCe;
    mmio_w8(p, base);
    udelay_busy(1u);
    return base;
}

void rtc_end(uint8_t base) {
    mmio_w8(next_io_pa(kScr2Rtc), static_cast<uint8_t>(base & ~kScr2RtCe));
    udelay_busy(1u);
}

void rtc_send(uint8_t base, uint8_t val) {
    for (int i = 7; i >= 0; --i) {
        rtc_clock_bit(base, ((val >> i) & 1u) ? kScr2RtData : 0u);
    }
}

uint8_t next_rtc_read(uint8_t reg) {
    const uint32_t p = next_io_pa(kScr2Rtc);
    const uint8_t base = rtc_begin();
    rtc_send(base, reg);
    uint8_t val = 0;
    for (int i = 0; i < 8; ++i) {
        rtc_clock_bit(base, 0u);
        val = static_cast<uint8_t>((val << 1) | ((mmio_r8(p) & kScr2RtData) ? 1u : 0u));
    }
    rtc_end(base);
    return val;
}

void next_rtc_write(uint8_t reg, uint8_t val) {
    const uint8_t base = rtc_begin();
    rtc_send(base, static_cast<uint8_t>(reg | 0x80u));
    rtc_send(base, val);
    rtc_end(base);
}

uint64_t rtc_read_epoch() {
    if (next_rtc_read(kRtcStatus) & kRtcStatusNew) {
        // MCCS1850: 32-bit big-endian seconds counter at 0x20..0x23.
        uint32_t secs = 0;
        for (uint8_t i = 0; i < 4u; ++i) {
            secs = (secs << 8) | next_rtc_read(static_cast<uint8_t>(0x20u + i));
        }
        return secs;
    }
    // MC68HC68T1: BCD registers at 0x20..0x26.
    const uint32_t sec = hal::bcd_to_bin(next_rtc_read(0x20u) & 0x7Fu);
    const uint32_t min = hal::bcd_to_bin(next_rtc_read(0x21u) & 0x7Fu);
    const uint8_t hraw = next_rtc_read(0x22u);
    uint32_t hour = 0;
    if (hraw & 0x80u) {
        hour = hal::bcd_to_bin(hraw & 0x1Fu) % 12u;
        if (hraw & 0x20u) hour += 12u;
    } else {
        hour = hal::bcd_to_bin(hraw & 0x3Fu);
    }
    const uint32_t mday = hal::bcd_to_bin(next_rtc_read(0x24u) & 0x3Fu);
    const uint32_t mon  = hal::bcd_to_bin(next_rtc_read(0x25u) & 0x1Fu);
    const uint8_t yraw  = next_rtc_read(0x26u);
    uint32_t yr = static_cast<uint32_t>((yraw >> 4) * 10u + (yraw & 0x0Fu));
    if (yr < 69u) yr += 100u;
    return hal::civil_to_unix(1900u + yr, mon, mday, hour, min, sec);
}

[[noreturn]] void halt() {
    asm volatile("ori.w #0x0700, %sr");
    for (;;) asm volatile("stop #0x2700");
}

[[noreturn]] void shutdown() {
    asm volatile("ori.w #0x0700, %sr");
    const bool is_new = (next_rtc_read(kRtcStatus) & kRtcStatusNew) != 0u;
    const uint8_t sec_reg = is_new ? 0x23u : 0x20u;
    const uint8_t sec = next_rtc_read(sec_reg);
    for (uint32_t ms = 0; ms < 2000u && next_rtc_read(sec_reg) == sec; ++ms) udelay_busy(1000u);
    for (uint32_t ms = 0; ms < 850u; ++ms) udelay_busy(1000u);
    if (is_new) {
        next_rtc_write(0x31u, static_cast<uint8_t>(next_rtc_read(0x31u) | kRtcPowerDown));
    } else {
        next_rtc_write(0x32u, static_cast<uint8_t>(next_rtc_read(0x32u) | kRtcPowerDown));
    }
    halt();
}

[[noreturn]] void reboot() {
    asm volatile("ori.w #0x0700, %sr");
    mmio_w32(next_io_pa(kRegIntrMask), 0u);
    next_quiesce();
    (void)mmio_r8(scc_a_ctrl());
    scc_wr(9u, 0xC0u);
    mmio_w8(next_dev_pa(kDevTimerCsr), 0u);
    next_rom_reset_asm(g_is_040 ? 0x01000000u : 0x00000000u, g_is_040 ? 1u : 0u);
}

// =========================================================================
// Memory SIMM discovery (from arch/m68k/next/boot/main.c)
// =========================================================================
void simm_sizes(uint32_t machine, uint32_t& m16, uint32_t& m4, uint32_t& m1) {
    if (machine == kMachColor) {
        m16 = 0x00800000u; m4 = 0x00200000u; m1 = 0x00080000u;
    } else if (machine == kMachTurbo || machine == kMachTurboColor || machine == kMachCubeTurbo) {
        m16 = 0x02000000u; m4 = 0x00800000u; m1 = 0x00200000u;
    } else {
        m16 = 0x01000000u; m4 = 0x00400000u; m1 = 0x00100000u;
    }
}

void detect_memory(uint32_t mon_global) {
    struct Chunk { uint32_t base; uint32_t size; };
    Chunk chunks[4]{};
    uint32_t n = 0;

    if (mon_global >= kNextRamBase && mon_global < 0x10000000u) {
        const auto* mg = reinterpret_cast<const uint8_t*>(mon_global);
        uint32_t m16 = 0, m4 = 0, m1 = 0;
        simm_sizes(g_machine, m16, m4, m1);
        for (uint32_t i = 0; i < 4u; ++i) {
            const uint32_t base = kNextRamBase + i * m16;
            uint32_t sz = 0;
            switch (mg[i] & 0x03u) {
            case 1u: sz = m16; break;
            case 2u: sz = m4;  break;
            case 3u: sz = m1;  break;
            default: continue;
            }
            if (n > 0u && chunks[n - 1u].base + chunks[n - 1u].size == base) {
                chunks[n - 1u].size += sz;
            } else {
                chunks[n++] = {base, sz};
            }
        }
        if (n > 0u && chunks[n - 1u].size > 0x4000u) {
            chunks[n - 1u].size -= 0x2000u; // ROM data at top of RAM
        }
    }
    if (n == 0u) {
        chunks[0] = {kNextRamBase, 64u * 1024u * 1024u};
        n = 1u;
    }

    // Reserve kernel image + SRP page tables (256 KiB after _kernel_end).
    const uint32_t kern_end = (static_cast<uint32_t>(reinterpret_cast<uintptr_t>(_kernel_end)) + 4095u) & ~4095u;
    const uint32_t pt_limit = kern_end + 256u * 1024u;
    m68k::mmu_begin_srp(kern_end, pt_limit, g_is_040);

    // Map all detected RAM chunks cacheable in SRP.
    for (uint32_t i = 0; i < n; ++i) {
        (void)m68k::srp_map_range(chunks[i].base, chunks[i].size, false);
    }
    // Map I/O space (4 MiB), ROM (256 KiB), and VRAM (2 MiB) uncached in SRP.
    (void)m68k::srp_map_range(kNextIoBase, kNextIoSize, true);
    (void)m68k::srp_map_range(g_is_040 ? 0x01000000u : 0x00000000u, 0x00040000u, true);
    (void)m68k::srp_map_range(next_vram_base(), kNextVramSize, true);

    const uint32_t reserved_end = m68k::mmu_enable();

    // Publish usable RAM regions (trimming everything below reserved_end in chunk 0).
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

const char* next_platform_name() {
    switch (g_machine) {
    case kMachCube030:    return "next-cube030";
    case kMachStation:    return "next-station";
    case kMachCube:       return "next-cube";
    case kMachColor:      return "next-station-color";
    case kMachTurbo:      return "next-station-turbo";
    case kMachTurboColor: return "next-station-turbo-color";
    case kMachCubeTurbo:  return "next-cube-turbo";
    default:              return "next";
    }
}

uint32_t pci_read32(uint8_t, uint8_t, uint8_t, uint16_t) { return 0xFFFFFFFFu; }
void pci_write32(uint8_t, uint8_t, uint8_t, uint16_t, uint32_t) {}
hal::CpuId current_cpu_id() { return 0; }
const char* cpu_start(hal::CpuId, void (*)(hal::CpuId)) { return "unsupported"; }
void ipi_send(hal::CpuId) {}
void cpu_idle() { asm volatile("nop"); }

} // namespace

extern "C" [[noreturn]] void hal_main(uint32_t mon_global) {
    // Detect NeXT machine type from SCR1 / TMC_SCR1 (from arch/m68k/next/boot/main.c).
    const uint32_t scr1 = mmio_r32(next_io_pa(kRegScr1));
    g_machine = (scr1 >> 12) & 0xFu;
    if (g_machine == kMachTurbo) {
        g_machine = (mmio_r32(next_io_pa(kRegTmcScr1)) >> 12) & 0xFu;
    }
    g_is_040 = (g_machine != kMachCube030);
    g_bmap = g_is_040 ? kNextBmapOffset : 0u;
    g_is_turbo = (g_machine == kMachTurbo || g_machine == kMachTurboColor || g_machine == kMachCubeTurbo);
    g_is_color = (g_machine == kMachColor || g_machine == kMachTurboColor);

    // Mask all interrupts and stop any ROM-active DMA channels immediately.
    mmio_w32(next_io_pa(kRegIntrMask), 0u);
    next_quiesce();
    scc_init();

    // Extract Ethernet MAC address from ROM mon_global (MG_ETHERADDR = +788) or ROM header.
    const bool has_mg = (mon_global >= kNextRamBase && mon_global < 0x10000000u);
    bool got_mac = false;
    if (has_mg) {
        const auto* mg_mac = *reinterpret_cast<const uint8_t* const*>(mon_global + 788u);
        const uintptr_t mac_pa = reinterpret_cast<uintptr_t>(mg_mac);
        if (mac_pa >= kNextRamBase && mac_pa < 0x10000000u && (mg_mac[0] != 0xFFu || mg_mac[1] != 0xFFu)) {
            for (int i = 0; i < 6; ++i) g_ethaddr[i] = mg_mac[i];
            got_mac = true;
        }
    }
    if (!got_mac) {
        const auto* rom_mac = reinterpret_cast<const uint8_t*>(g_is_040 ? 0x01000008u : 0x00000008u);
        if (rom_mac[0] != 0xFFu || rom_mac[1] != 0xFFu) {
            for (int i = 0; i < 6; ++i) g_ethaddr[i] = rom_mac[i];
        }
    }

    // Extract optional ROM monitor boot arguments on 68040 ROMs (mon_global + 244).
    g_cmdline[0] = '\0';
    if (g_is_040 && has_mg) {
        const char* arg = *reinterpret_cast<const char* const*>(mon_global + 244u);
        if (arg && reinterpret_cast<uintptr_t>(arg) >= kNextRamBase) {
            while (*arg && *arg != ' ') ++arg;
            while (*arg == ' ') ++arg;
            size_t i = 0;
            while (i + 1 < sizeof(g_cmdline) && arg[i]) {
                g_cmdline[i] = arg[i];
                ++i;
            }
            g_cmdline[i] = '\0';
        }
    }

    // Register board hooks for shared m68k MMU/trap layer.
    m68k::g_board = m68k::BoardOps{
        .is_mmio = next_is_mmio,
        .handle_irq = next_handle_irq,
        .console_write = console_write,
        .console_putc = console_putc,
        .halt = halt,
    };

    // Detect SIMM RAM, build SRP identity map, and enable 68030/68040 MMU + caches.
    detect_memory(mon_global);

    // Register NeXT platform devices: NCR53C90 ESP SCSI, Fujitsu MB8795 Ethernet, and VRAM framebuffer.
    g_platform_dev_count = 0;
    {
        hal::PlatformDevice esp{};
        esp.phys = next_dev_pa(kDevEsp);
        esp.size = 0x1000u;
        esp.irq = kIrqBitScsi + 1u;
        esp.kind = abi::kPlatformNextEsp;
        esp.clock_khz = g_is_turbo ? 25000u : 20000u;
        const char* c = "next,esp";
        for (size_t i = 0; c[i]; ++i) esp.compat[i] = c[i];
        g_platform_devs[g_platform_dev_count++] = esp;

        hal::PlatformDevice enet{};
        enet.phys = next_dev_pa(kDevEnet);
        enet.size = 0x1000u;
        enet.irq = kIrqBitEnetRxDma + 1u;
        enet.kind = abi::kPlatformNextEnet;
        for (int i = 0; i < 6; ++i) enet.mac[i] = g_ethaddr[i];
        const char* ec = "next,mb8795";
        for (size_t i = 0; ec[i]; ++i) enet.compat[i] = ec[i];
        g_platform_devs[g_platform_dev_count++] = enet;

        hal::PlatformDevice fb{};
        fb.phys = next_vram_base();
        fb.size = kNextVramSize;
        fb.irq = 0u;
        fb.kind = abi::kPlatformNextFb;
        const char* fc = g_is_color ? (g_is_turbo ? "next,fb-turbo-color" : "next,fb-color")
                                    : (g_is_turbo ? "next,fb-turbo-mono"  : "next,fb-mono");
        for (size_t i = 0; fc[i]; ++i) fb.compat[i] = fc[i];
        g_platform_devs[g_platform_dev_count++] = fb;
    }

    const uint32_t mod_count = hal::fill_boot_modules(g_boot_modules);

    const hal::HalOps ops{
        .console_putc = console_putc,
        .console_write = console_write,
        .console_write_screen = nullptr,
        .timer_now = timer_now,
        .clock_source = []() -> const char* { return "next-eventc"; },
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
        .console_irq = kIrqBitScc + 1u,
        .reserved_pad = 0,
        .console_phys = scc_a_ctrl(),
        .blk_mmio_phys = 0,
        .net_mmio_phys = 0,
        .blk_io_port = 0,
        .net_io_port = 0,
        .blk_irq = 0,
        .net_irq = 0,
        .arch_name = "m68k",
        .platform_name = next_platform_name(),
        .fb_phys = g_is_color ? next_vram_base() : 0u,
        .fb_width = g_is_color ? 1120u : 0u,
        .fb_height = g_is_color ? 832u : 0u,
        .fb_pitch = g_is_color ? ((g_is_turbo ? 1120u : 1152u) * 2u) : 0u,
        .fb_bpp = g_is_color ? 16u : 0u,
        .call_frame = 8,
        .cmdline = g_cmdline[0] ? g_cmdline : nullptr,
        .platform_devices = g_platform_dev_count ? g_platform_devs : nullptr,
        .platform_device_count = g_platform_dev_count,
    };

    kern_main(ops, boot);
}
