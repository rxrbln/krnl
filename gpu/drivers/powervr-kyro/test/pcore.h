// Model of the KYRO II PCore threads for the host test: the T0/T1 boot, COMIF calls and the CCB packets of synthetic
// PMX2 firmware images, whose functions are tagged words, and BG3D render packets run through the ISP model
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace emu {

// Words of the synthetic images: class 9, which has no register operands to remap (kyro_ucode.c operands)
constexpr uint32_t kTagFn = 0x9e000000u, kTagBoot = 0x9f000000u, kTagEnd = 0x9fffffffu, kTagThread = 0x9d000000u, kTagReg = 0x9c000000u;
enum Fn : uint32_t { kFnSetMask = 1, kFnDumpMask, kFnRender, kFnEvt001, kFnEvt400, kFnKicker, kFnT0Init, kFnT1Init, kFnTaStart, kFnTaFlush, kFn2dFill, kFn2dBlit, kFnOther };
// What the T0 Init table names, each by a tag and a word that a fixup fills with the low 28 bits of the address
enum BootId : uint32_t {
    kBootT0Status = 1, kBootT1Status, kBootT0Base, kBootT0Read, kBootT1Base, kBootT1Read, kBootT0Comif, kBootT1Comif, kBootIsrComif, kBootDump,
    kBootEvents, kBootT1Init, kBootSplit, kBootIds
};
constexpr uint32_t kRenderLatency = 50; // microseconds from a render packet to its status

struct PCore {
    std::vector<uint8_t>* vram = nullptr;
    uint32_t fb_phys = 0, reg_phys = 0;
    std::function<void(const std::string&)> error = [](const std::string&) {};
    std::function<bool(const uint32_t* pairs, uint32_t count)> render; // false: the ISP reported an error
    uint64_t clock = 0;                // microseconds, advanced by the driver's waits
    std::vector<uint32_t> pending;     // a render packet not yet run
    uint32_t pending_status = 0;
    uint64_t due = 0;
    bool booted = false;
    uint32_t addr[kBootIds] = {}; // VRAM offsets from the T0 Init table
    uint32_t event_mask = 0, cursor[2] = {};
    uint64_t comif_calls = 0, packets = 0, renders = 0, dumps = 0, d2_fills = 0, d2_blits = 0;

    uint32_t rd(uint32_t off) const {
        if (off + 4 > vram->size()) return 0;
        return uint32_t{(*vram)[off]} | uint32_t{(*vram)[off + 1]} << 8 | uint32_t{(*vram)[off + 2]} << 16 | uint32_t{(*vram)[off + 3]} << 24;
    }
    void wr(uint32_t off, uint32_t v) {
        if (off + 4 > vram->size()) return error("PCore write outside video memory");
        for (int i = 0; i < 4; ++i) (*vram)[off + i] = static_cast<uint8_t>(v >> (8 * i));
    }
    bool dev(uint32_t a, uint32_t& off) const {
        if (a < fb_phys || a - fb_phys >= vram->size()) return false;
        off = a - fb_phys;
        return true;
    }
    uint32_t fn_at(uint32_t off) const {
        const uint32_t w = rd(off);
        return (w & 0xff000000u) == kTagFn ? w & 0xffffff : 0;
    }
    // A spliced branch of the event table: its target from the 16-bit word offset in bits 18:5
    uint32_t branch_target(uint32_t at) const {
        const uint32_t w = rd(at + 8);
        if ((w & 0xf800001fu) != 0xf0000004u) return ~0u;
        const int32_t rel = static_cast<int16_t>(static_cast<uint16_t>((w & 0x7ffe0u) >> 3));
        return at + 12 + static_cast<uint32_t>(rel);
    }

    // The driver started thread 0 at entry + 4 with the reset register released
    void boot(uint32_t entry_reg, uint32_t reset, uint32_t translation) {
        uint32_t init;
        if (reset != 0x7fff) return error("PCore started with the reset register " + std::to_string(reset));
        if (translation != (fb_phys & 0xfc000000u)) return error("PCore core 1 translation " + std::to_string(translation));
        if (!dev(entry_reg + 4, init) || fn_at(init) != kFnT0Init) return error("thread 0 entry not at T0BootCode.Init");
        for (uint32_t at = init + 4;; at += 8) {
            const uint32_t tag = rd(at);
            if (tag == kTagEnd) break;
            if ((tag & 0xff000000u) != kTagBoot || (tag & 0xffffff) >= kBootIds) return error("T0 Init table entry " + std::to_string(tag));
            if ((tag & 0xffffff) == kBootSplit) { // the T0 status address in two halves, the high one through a right shift
                addr[kBootSplit] = ((rd(at + 8) & 0xffff) << 16 | (rd(at + 4) & 0xffff)) - fb_phys;
                at += 4;
                continue;
            }
            addr[tag & 0xffffff] = (rd(at + 4) & 0x0fffffffu) - (fb_phys & 0x0fffffffu);
        }
        if (addr[kBootSplit] != addr[kBootT0Status]) return error("fixup of the high half without its shift");
        for (uint32_t i = 1; i < kBootIds; ++i)
            if (!addr[i] || addr[i] >= vram->size()) return error("T0 Init table without entry " + std::to_string(i));
        if (fn_at(addr[kBootT1Init]) != kFnT1Init || (rd(addr[kBootT1Init] + 4) & 0xff000003u) != (kTagThread | 1))
            return error("T1 Init without its thread number");
        // the event table: 0x001 and 0x400 to RT3D, 0x800 to the kicker, the loop back after them
        static constexpr uint32_t kMask[3] = {0x001, 0x400, 0x800}, kFn[3] = {kFnEvt001, kFnEvt400, kFnKicker};
        uint32_t kicker = 0, evt001 = 0;
        for (uint32_t i = 0; i < 3; ++i) {
            const uint32_t at = addr[kBootEvents] + i * 16, target = branch_target(at);
            if ((rd(at + 4) >> 3 & 0xfff) != kMask[i] || target == ~0u || fn_at(target) != kFn[i] || !(rd(at + 16) & 0x80))
                return error("event " + std::to_string(kMask[i]) + " not spliced to its handler");
            if (i == 0) evt001 = target;
            if (i == 2) kicker = target;
        }
        if ((rd(addr[kBootEvents] + 48 + 4) & 0xf0000000u) != 0xf0000000u) return error("event table without its loop back");
        // a register of T1BOOT exported to RT3D: the instruction after the kicker and the import after event 0x001 agree
        if ((rd(evt001 + 4) & 0xff000000u) != kTagReg || (rd(evt001 + 4) & 31) != (rd(kicker + 4) >> 19 & 31))
            return error("register import of RT3D differs from T1BOOT's register");
        if (rd(addr[kBootT0Comif] + 8) != reg_phys + 0x40 || rd(addr[kBootT1Comif] + 8) != reg_phys + 0x50 || rd(addr[kBootIsrComif] + 8) != reg_phys + 0x40)
            return error("COMIF without its doorbell");
        wr(addr[kBootT0Status], rd(addr[kBootT0Status]) | 1);
        wr(addr[kBootT1Status], rd(addr[kBootT1Status]) | 1);
        booted = true, cursor[0] = cursor[1] = 0, pending.clear();
    }

    // Time passes: a render packet runs once it is due
    void tick(uint64_t now) {
        clock = now;
        if (pending.empty() || clock < due) return;
        std::vector<uint32_t> p;
        p.swap(pending);
        ++renders;
        const bool ok = render && render(p.data(), 162);
        wr(pending_status + 0x10, ok ? 0x3u : 0xf1u);
    }
    void doorbell(uint32_t thread, uint32_t v) {
        if (!booted) return error("doorbell before the boot");
        if (v == 0x8001) return comif(thread);
        if (v != 1) return error("doorbell value " + std::to_string(v));
        ccb(thread);
    }
    void comif(uint32_t thread) {
        const uint32_t block = addr[thread ? kBootT1Comif : kBootT0Comif];
        uint32_t entry;
        ++comif_calls;
        if (!dev(rd(block), entry)) return error("COMIF entry outside video memory");
        if (thread != 1 || fn_at(entry) != kFnSetMask) return error("COMIF call of an unknown function");
        event_mask = rd(block + 0x20);
        wr(block + 4, rd(block + 4) | 1);
    }
    void ccb(uint32_t thread) {
        uint32_t base, ctl;
        if (thread != 0) return error("packet on the CCB of thread 1");
        if (!dev(rd(addr[kBootT0Base]), base) || !dev(rd(addr[kBootT0Read]), ctl)) return error("CCB without its ring");
        const uint32_t at = base + cursor[0], length = rd(at);
        uint32_t entry;
        if (length < 8 || length > 0x1000 || (length & 3) || !dev(rd(at + 4), entry)) return error("CCB packet of " + std::to_string(length) + " bytes");
        ++packets;
        std::vector<uint32_t> p(length / 4);
        for (uint32_t i = 0; i < p.size(); ++i) p[i] = rd(at + i * 4);
        switch (fn_at(entry)) {
        case kFnDumpMask:
            ++dumps;
            wr(addr[kBootDump] + 0x28, event_mask);
            break;
        case kFnRender: {
            uint32_t status;
            if (length != 0x5c0 || p[2] != 0x40 || p[0x2c / 4] != 162 || 0x60 + 162 * 8 > length) return error("BG3D render packet layout");
            if (!dev(p[0x24 / 4], status) || rd(status + 0x10) != 1) return error("BG3D status slot not prepared");
            if (!pending.empty()) return error("BG3D render packet during a render");
            for (uint32_t i = 0; i < 162; ++i) { // each register of the packet once
                const uint32_t r = p[0x60 / 4 + 2 * i];
                const bool known = (r >= 0x400 && r < 0x600) || (r >= 0x608 && r <= 0x67c) || r == 0xc04 || r == 0xbfc || r == 0xc08 || r == 0xc30;
                for (uint32_t j = 0; j < i; ++j)
                    if (p[0x60 / 4 + 2 * j] == r) return error("BG3D pair of register " + std::to_string(r) + " twice");
                if (!known || (r & 3)) return error("BG3D pair of register " + std::to_string(r));
            }
            pending.assign(p.begin() + 0x60 / 4, p.begin() + 0x60 / 4 + 2 * 162), pending_status = status, due = clock + kRenderLatency;
            break;
        }
        case kFn2dFill: {
            if (length != 0x40) return error("2D fill packet length");
            const uint32_t fmt = p[0x08 / 4], bpp = fmt >> 24, colour = p[0x0c / 4];
            uint32_t dst_off = 0, fence_off = 0;
            if (bpp < 1 || bpp > 4 || !dev(p[0x10 / 4], dst_off) || !dev(p[0x2c / 4], fence_off))
                return error("2D fill packet addresses or format");
            const uint32_t stride_px = p[0x14 / 4];
            const uint32_t x = p[0x18 / 4] & 0xffffu, w = p[0x18 / 4] >> 16;
            const uint32_t h = p[0x1c / 4] & 0xffffu, y = p[0x1c / 4] >> 16;
            if (x + w > stride_px || !w || !h) return error("2D fill rect bounds");
            const uint32_t pitch = stride_px * bpp;
            for (uint32_t row = 0; row < h; ++row) {
                for (uint32_t col = 0; col < w; ++col) {
                    const uint32_t pos = dst_off + (y + row) * pitch + (x + col) * bpp;
                    if (pos + bpp > vram->size()) return error("2D fill outside VRAM");
                    for (uint32_t k = 0; k < bpp; ++k) (*vram)[pos + k] = static_cast<uint8_t>(colour >> (8u * k));
                }
            }
            wr(fence_off, p[0x28 / 4]);
            ++d2_fills;
            break;
        }
        case kFn2dBlit: {
            if (length != 0x80) return error("2D blit packet length");
            if (p[0x30 / 4] != p[0x38 / 4] || p[0x34 / 4] != p[0x3c / 4]) return error("2D blit fence pair mismatch");
            const uint32_t fmt = p[0x40 / 4], bpp = fmt >> 24;
            uint32_t src_off = 0, dst_off = 0, fence_off = 0;
            if (bpp < 1 || bpp > 4 || !dev(p[0x08 / 4], src_off) || !dev(p[0x0c / 4], dst_off) || !dev(p[0x34 / 4], fence_off))
                return error("2D blit packet addresses or format");
            const uint32_t h = p[0x10 / 4] & 0xffffu, sx = p[0x10 / 4] >> 16;
            const uint32_t sy = p[0x14 / 4] & 0xffffu, dy = p[0x14 / 4] >> 16;
            const uint32_t dx = p[0x18 / 4] & 0xffffu, w = p[0x18 / 4] >> 16;
            const uint32_t dst_stride = p[0x1c / 4] & 0xffffu, src_stride = p[0x1c / 4] >> 16;
            if (!w || !h || sx + w > src_stride || dx + w > dst_stride) return error("2D blit rect bounds");
            const uint32_t spitch = src_stride * bpp, dpitch = dst_stride * bpp;
            for (uint32_t row = 0; row < h; ++row) {
                for (uint32_t col = 0; col < w; ++col) {
                    const uint32_t spos = src_off + (sy + row) * spitch + (sx + col) * bpp;
                    const uint32_t dpos = dst_off + (dy + row) * dpitch + (dx + col) * bpp;
                    if (spos + bpp > vram->size() || dpos + bpp > vram->size()) return error("2D blit outside VRAM");
                    for (uint32_t k = 0; k < bpp; ++k) (*vram)[dpos + k] = (*vram)[spos + k];
                }
            }
            wr(fence_off, p[0x30 / 4]);
            ++d2_blits;
            break;
        }
        default:
            return error("CCB packet of an unknown function");
        }
        cursor[0] = (cursor[0] + length) & 0xffff;
        wr(ctl, cursor[0]);
    }
};

} // namespace emu
