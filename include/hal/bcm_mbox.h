// Shared Broadcom VideoCore Property Mailbox protocol definitions and helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace hal::bcm {

// Mailbox 0 (read) / Mailbox 1 (write) register offsets
inline constexpr uint32_t kMboxRead   = 0x00u;
inline constexpr uint32_t kMboxStatus = 0x18u;
inline constexpr uint32_t kMboxWrite  = 0x20u;

inline constexpr uint32_t kMboxFull   = 0x80000000u;
inline constexpr uint32_t kMboxEmpty  = 0x40000000u;
inline constexpr uint32_t kMboxRespOk = 0x80000000u;
inline constexpr uint8_t  kMboxPropCh = 8u;

// VideoCore bus address aliases
inline constexpr uint32_t kVcBusAliasL2       = 0x40000000u; // BCM2835 (L2 coherent)
inline constexpr uint32_t kVcBusAliasUncached = 0xC0000000u; // BCM2836 to BCM2711 (uncached direct)

// Seen from the bus of the VideoCore: the alias of RAM as the ARM cores see it uncached, which tells apart the SoCs by
// the physical address of any of their peripherals, and a peripheral
constexpr uint32_t vc_ram_alias(uint64_t peripheral_phys) { return peripheral_phys >> 24 == 0x20u ? kVcBusAliasL2 : kVcBusAliasUncached; }
constexpr uint32_t vc_peripheral(uint64_t phys) { return 0x7E000000u | (static_cast<uint32_t>(phys) & 0x00FFFFFFu); }

// Property Mailbox tags
inline constexpr uint32_t kTagGetBoardRevision = 0x00010002u;
inline constexpr uint32_t kTagGetDmaChannels  = 0x00060001u;
inline constexpr uint32_t kTagGetBoardMac     = 0x00010003u;
inline constexpr uint32_t kTagGetArmMemory    = 0x00010005u;
inline constexpr uint32_t kTagSetPowerState   = 0x00028001u;
inline constexpr uint32_t kTagGetClockRate    = 0x00030002u;
inline constexpr uint32_t kTagGetMaxClockRate = 0x00030004u;
inline constexpr uint32_t kTagGetTemperature  = 0x00030006u;
inline constexpr uint32_t kTagGetMinClockRate = 0x00030007u;
inline constexpr uint32_t kTagGetMaxTemp      = 0x0003000Au;
inline constexpr uint32_t kTagGetEdidBlock    = 0x00030020u;
inline constexpr uint32_t kTagGetDomainState  = 0x00030030u;
inline constexpr uint32_t kTagNotifyXhciReset = 0x00030058u;
inline constexpr uint32_t kTagSetClockState   = 0x00038001u;
inline constexpr uint32_t kTagSetClockRate    = 0x00038002u;
inline constexpr uint32_t kTagSetDomainState  = 0x00038030u;
inline constexpr uint32_t kTagSetGpioState    = 0x00038041u;
inline constexpr uint32_t kTagAllocFb         = 0x00040001u;
inline constexpr uint32_t kTagGetPitch        = 0x00040008u;
inline constexpr uint32_t kTagGetPhysWh       = 0x00040003u;
inline constexpr uint32_t kTagSetPhysWh       = 0x00048003u;
inline constexpr uint32_t kTagSetVirtWh       = 0x00048004u;
inline constexpr uint32_t kTagSetDepth        = 0x00048005u;
inline constexpr uint32_t kTagSetPixelOrder   = 0x00048006u;
inline constexpr uint32_t kTagSetVirtOffset   = 0x00048009u;
inline constexpr uint32_t kTagSetCursorInfo   = 0x00008010u;
inline constexpr uint32_t kTagSetCursorState  = 0x00008011u;

inline constexpr uint32_t kClockEmmc          = 1u;
inline constexpr uint32_t kClockUart          = 2u;
inline constexpr uint32_t kClockArm           = 3u;
inline constexpr uint32_t kClockCore          = 4u;
inline constexpr uint32_t kClockV3d           = 5u;
inline constexpr uint32_t kClockPixel         = 9u;
inline constexpr uint32_t kClockEmmc2         = 12u;
inline constexpr uint32_t kPowerUsb           = 3u;
inline constexpr uint32_t kPowerV3d           = 10u;
// of kTagGetDomainState and kTagSetDomainState
inline constexpr uint32_t kDomainV3d          = 11u;
inline constexpr uint32_t kDomainArm          = 22u;

struct MboxFb {
    uint32_t phys = 0;
    uint32_t size = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t virt_height = 0;
    uint32_t pitch = 0;
    uint32_t bpp = 0;
};

template <typename Read32, typename Write32, typename PreWrite, typename PostRead>
inline bool mbox_call(uintptr_t mbox_va, volatile uint32_t* buf, uint64_t buf_pa,
                      uint32_t bus_alias, uint8_t ch,
                      Read32 rd32, Write32 wr32, PreWrite pre_write, PostRead post_read,
                      uint32_t max_wait = 200000u, uint32_t max_tries = 400000u) {
    if (!mbox_va || !buf || buf_pa >= 0x40000000ULL) return false;
    pre_write();
    const uint32_t msg = ((static_cast<uint32_t>(buf_pa) | bus_alias) & ~0xFu) | (ch & 0xFu);
    for (uint32_t i = 0; i < max_wait; ++i) {
        if ((rd32(mbox_va + kMboxStatus) & kMboxFull) == 0u) break;
    }
    if (rd32(mbox_va + kMboxStatus) & kMboxFull) return false;
    wr32(mbox_va + kMboxWrite, msg);

    // The kernel and several drivers share the FIFO and one may take the answer of another: then the buffer has it.
    for (uint32_t tries = 0; tries < max_tries; ++tries) {
        const bool empty = (rd32(mbox_va + kMboxStatus) & kMboxEmpty) != 0u;
        if (!empty && rd32(mbox_va + kMboxRead) == msg) break;
        if (tries % 1024u != 1023u) continue;
        post_read();
        if (buf[1] != 0u) break;
    }
    post_read();
    return buf[1] == kMboxRespOk;
}

// One tag: its values go in and come back. buf has words + 6 words.
template <typename CallFn>
inline bool mbox_tag(volatile uint32_t* buf, uint32_t tag, uint32_t* values, uint32_t words, CallFn call_fn) {
    buf[0] = (words + 6u) * 4u;
    buf[1] = 0u;
    buf[2] = tag;
    buf[3] = words * 4u;
    buf[4] = 0u;
    for (uint32_t i = 0; i < words; ++i) buf[5u + i] = values[i];
    buf[5u + words] = 0u;
    if (!call_fn() || !(buf[4] & kMboxRespOk)) return false;
    for (uint32_t i = 0; i < words; ++i) values[i] = buf[5u + i];
    return true;
}

template <typename CallFn>
inline bool mbox_init_fb(volatile uint32_t* buf, uint32_t width, uint32_t height,
                         uint32_t virt_height, uint32_t bpp, CallFn call_fn, MboxFb& out) {
    out = MboxFb{};
    buf[0]  = 35u * 4u;
    buf[1]  = 0u;
    buf[2]  = kTagSetPhysWh;
    buf[3]  = 8u;
    buf[4]  = 8u;
    buf[5]  = width;
    buf[6]  = height;
    buf[7]  = kTagSetVirtWh;
    buf[8]  = 8u;
    buf[9]  = 8u;
    buf[10] = width;
    buf[11] = virt_height;
    buf[12] = kTagSetVirtOffset;
    buf[13] = 8u;
    buf[14] = 8u;
    buf[15] = 0u;
    buf[16] = 0u;
    buf[17] = kTagSetDepth;
    buf[18] = 4u;
    buf[19] = 4u;
    buf[20] = bpp;
    buf[21] = kTagSetPixelOrder;
    buf[22] = 4u;
    buf[23] = 4u;
    buf[24] = 0u; // BGR -> XRGB8888 in little-endian
    buf[25] = kTagAllocFb;
    buf[26] = 8u;
    buf[27] = 4u;
    buf[28] = 4096u;
    buf[29] = 0u;
    buf[30] = kTagGetPitch;
    buf[31] = 4u;
    buf[32] = 0u;
    buf[33] = 0u;
    buf[34] = 0u;

    if (!call_fn()) return false;
    const uint32_t addr  = buf[28] & 0x3FFFFFFFu;
    const uint32_t pitch = buf[33];
    const uint32_t got_w = buf[5];
    const uint32_t got_h = buf[6];
    if (!addr || !pitch || !got_w || !got_h) return false;
    out.phys        = addr;
    out.size        = buf[29] ? buf[29] : pitch * got_h;
    out.width       = got_w;
    out.height      = got_h;
    out.virt_height = buf[11] >= got_h ? buf[11] : got_h;
    out.pitch       = pitch;
    out.bpp         = buf[20];
    return true;
}

} // namespace hal::bcm
