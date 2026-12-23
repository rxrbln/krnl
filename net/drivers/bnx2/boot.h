// BCM5709 management processor shared memory and NetXtreme II firmware formats.
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stddef.h>
#include "abi/endian.h"

namespace net::bnx2 {

constexpr uint32_t kConfig = 0x68, kWindowAddr = 0x78, kWindowData = 0x80, kMiscId = 0x808;
constexpr uint32_t kWindowEnable = 1u << 7, kReset = 3u << 8;
constexpr uint32_t kScratch = 0x160000, kFunctionId = 0x1400a0;

struct Port {
    uint32_t function, bootcode, mac_hi, mac_lo, shared;
};

// Use the MCP's function ID even if the board swaps PCI functions. Save and
// restore the indirect register window, including on a failed signature check.
template<class Regs>
bool read_port(Regs& regs, Port& port) {
    const uint32_t cfg = regs.read(kConfig);
    if (cfg & kReset) return false;
    if (!(cfg & kWindowEnable)) regs.write(kConfig, cfg | kWindowEnable);
    const uint32_t saved = regs.read(kWindowAddr);
    auto indirect = [&](uint32_t addr) {
        regs.write(kWindowAddr, addr);
        return regs.read(kWindowData);
    };
    port.function = indirect(kFunctionId) >> 31;
    uint32_t base = 0x167c00; // Legacy bootcode without a directory
    if ((indirect(kScratch) & 0xffff0000u) == 0x53530000u)
        base = indirect(kScratch + 4u + 4u * port.function);
    bool ok = !(base & 3u) && base >= kScratch && base <= 0x16ffa8u &&
              (indirect(base + 0x20) & 0xffffff00u) == 0x44564900u;
    if (ok) {
        port.shared = base;
        port.bootcode = indirect(base + 0x4c);
        port.mac_hi = indirect(base + 0x50) & 0xffffu;
        port.mac_lo = indirect(base + 0x54);
        ok = (port.mac_hi | port.mac_lo) && !(port.mac_hi & 0x100u);
    }
    regs.write(kWindowAddr, saved);
    if (!(cfg & kWindowEnable)) regs.write(kConfig, cfg);
    (void)regs.read(kConfig);
    return ok;
}

inline bool early_revision(uint32_t chip) {
    const uint32_t id = chip & 0xfffffff0u;
    return id == 0x57090000u || id == 0x57090010u;
}

// MIPS has five entries (entry PC, text, data, rodata). RV2P has two
// instruction streams, each followed in the header by eight fixup indices.
inline bool valid_image(const uint8_t* bytes, size_t size, bool mips) {
    const unsigned count = mips ? 5 : 2, stride = mips ? 40 : 44;
    const unsigned header = count * stride;
    if (!bytes || size < header) return false;
    for (unsigned i = 0; i < count; ++i) {
        const uint8_t* entry = bytes + i * stride;
        for (unsigned j = 0; j < (mips ? 3u : 1u); ++j) {
            const uint8_t* section = entry + (mips ? 4 : 0) + j * 12;
            const uint32_t addr = abi::rd_be32(section);
            const uint32_t len = abi::rd_be32(section + 4);
            const uint32_t off = abi::rd_be32(section + 8);
            if (j && !len) continue;
            if (!len || (len % (mips ? 4u : 8u)) || (off & 3u) || off < header || off > size || len > size - off)
                return false;
            if (mips) {
                if ((addr & 3u) || addr < 0x08000000u || addr >= 0x08010000u || len > 0x08010000u - addr)
                    return false;
                const uint32_t pc = abi::rd_be32(entry);
                if (!j && ((pc & 3u) || pc < addr || pc - addr >= len)) return false;
            } else {
                if (len > 8192 || addr != 0) return false;
                for (unsigned k = 0; k < 8; ++k)
                    if (abi::rd_be32(entry + 12 + k * 4) >= len / 4) return false;
            }
        }
    }
    return true;
}
} // namespace net::bnx2
