// Model of the Rendition Verite V2x00 for the host test: control registers, the held RISC that takes forced instructions,
// bus master command lists, the protocol of the GL microcode v2000gl.uc with its triangle and pixel engines, and what the
// hardware notes of mesa-remeber found (Fill Engine lockups, CPU FIFO stores, the byte order of the memory aperture)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/rendition-verite/verite_regs.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <functional>
#include <string>
#include <vector>

namespace emu {

namespace V = fb::verite;

inline uint32_t le32(const uint8_t* p) { return p[0] | uint32_t{p[1]} << 8 | uint32_t{p[2]} << 16 | uint32_t{p[3]} << 24; }
inline uint32_t be32(const uint8_t* p) { return uint32_t{p[0]} << 24 | uint32_t{p[1]} << 16 | uint32_t{p[2]} << 8 | p[3]; }
inline uint32_t swap_mode(uint32_t m, uint32_t v) { // MemEndian (spec table 5.4)
    switch (m & 3u) {
    case 1: return __builtin_bswap32(v);
    case 2: return (v & 0x00ff00ffu) << 8 | (v >> 8 & 0x00ff00ffu);
    case 3: return v >> 16 | v << 16;
    default: return v;
    }
}
inline float as_float(uint32_t w) {
    float f;
    memcpy(&f, &w, 4);
    return f;
}
inline int64_t f2i(float f, int frac) { return static_cast<int64_t>(std::floor(static_cast<double>(f) * static_cast<double>(1ll << frac))); }

struct Rgba {
    int c[4]; // r, g, b, a, 0..255
};

struct Verite {
    // Local memory: below gpu-srv's part (the microcode reserve) and from there; bytes as the CPU sees them
    std::vector<uint8_t> low = std::vector<uint8_t>(V::kUcReserve);
    std::vector<uint8_t> vram;
    uint8_t reg[256] = {};
    uint32_t endian = 0; // the MemEndian mode the bytes above are stored in
    std::function<void(const std::string&)> error;
    std::function<uint8_t*(uint32_t pa, uint32_t bytes)> host; // bus master reads of system memory
    std::function<void(uint32_t crtc_ctl)> ddc_out;              // the CRTCCtl DDC bits written
    std::function<uint32_t()> ddc_in;                            // CRTCCtl bits 6 (SCL) and 7 (SDA) as read

    // RISC: held, it takes forced instructions; released at the entry of a loaded module, it runs the GL protocol
    uint32_t rf[256] = {};
    bool held = true, running = false, halted = false, paused = false; // paused: held while running, nothing forced since
    uint32_t state_index = 0, state_ir = 0, jump = 0, flush_lines = 0;
    bool flushed = false;
    std::vector<uint8_t> image; // the module the driver should have loaded, big-endian ELF

    // Command lists and the FIFO of the microcode
    bool list = false, stuck = false; // stuck: the list in flight failed (DMA error)
    uint32_t list_at = 0;
    std::deque<uint32_t> fifo;
    std::deque<uint32_t> out; // output FIFO
    uint32_t prev = 0;        // the last command word, for repeats
    uint32_t pe[V::kPeRegs] = {}, uv_scale[2] = {}, uv_off[2] = {};
    bool scanout = true; // the CRT controller fetches: the Fill Engine locks the memory controller

    // DAC
    uint8_t dac[16] = {};
    uint32_t palette[256] = {}, pal_at = 0, pal_comp = 0, pal_val = 0;
    uint32_t crtc_status_reads = 0;

    // V1000 serial PLL shift register on DEVICE0 (0xc0)
    bool is_v1000 = false;
    uint32_t v1k_pll_shift = 0, v1k_pll_bits = 0, v1k_pll_latched = 0, v1k_pll_latches = 0;

    uint64_t triangles = 0, blits = 0, lists = 0, words = 0, states = 0, syncs = 0;
    std::function<bool(int, int)> dbg;

    void fail(const char* f, uint32_t a = 0, uint32_t b = 0) {
        char s[240];
        snprintf(s, sizeof(s), f, a, b);
        if (error) error(s);
    }

    // --- memory ---
    uint8_t* at(uint32_t a, uint32_t n) {
        if (a < V::kUcReserve) return a + n <= V::kUcReserve ? &low[a] : nullptr;
        return uint64_t{a} - V::kUcReserve + n <= vram.size() ? &vram[a - V::kUcReserve] : nullptr;
    }
    uint32_t word(uint32_t a) { // engine word: the left pixel in the high bits
        const uint8_t* p = at(a & ~3u, 4);
        if (!p) return fail("engine read beyond memory at %x", a), 0;
        return swap_mode(endian, le32(p));
    }
    void put_word(uint32_t a, uint32_t e) {
        uint8_t* p = at(a & ~3u, 4);
        if (!p) return fail("engine write beyond memory at %x", a);
        const uint32_t v = swap_mode(endian, e);
        p[0] = static_cast<uint8_t>(v), p[1] = static_cast<uint8_t>(v >> 8), p[2] = static_cast<uint8_t>(v >> 16), p[3] = static_cast<uint8_t>(v >> 24);
    }
    uint32_t pixel(uint32_t a, uint32_t cpp) {
        const uint32_t e = word(a);
        return cpp == 4 ? e : cpp == 2 ? e >> (16 - 8 * (a & 2u)) & 0xffffu : e >> (24 - 8 * (a & 3u)) & 0xffu;
    }
    void put_pixel(uint32_t a, uint32_t cpp, uint32_t v) {
        if (cpp == 4) return put_word(a, v);
        const uint32_t sh = cpp == 2 ? 16 - 8 * (a & 2u) : 24 - 8 * (a & 3u), m = (cpp == 2 ? 0xffffu : 0xffu) << sh;
        put_word(a, (word(a) & ~m) | (v << sh & m));
    }
    // A new MemEndian mode changes what the CPU sees of the same memory
    void set_endian(uint32_t m) {
        m &= 3u;
        if (m == endian) return;
        for (std::vector<uint8_t>* v : {&low, &vram})
            for (size_t i = 0; i + 4 <= v->size(); i += 4) {
                uint8_t* p = &(*v)[i];
                const uint32_t w = swap_mode(m, swap_mode(endian, le32(p)));
                p[0] = static_cast<uint8_t>(w), p[1] = static_cast<uint8_t>(w >> 8), p[2] = static_cast<uint8_t>(w >> 16), p[3] = static_cast<uint8_t>(w >> 24);
            }
        endian = m;
    }

    // --- registers ---
    uint32_t reg32(uint32_t off) { return le32(&reg[off]); }
    void store(uint32_t off, uint32_t v, uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) reg[off + i] = static_cast<uint8_t>(v >> 8 * i);
    }
    uint32_t read(uint32_t off, uint32_t n) {
        if (off + n > 256 || off % n) return fail("register read %x", off), 0;
        if (is_v1000 && off == 0xc0 && n == 1) {
            if (v1k_pll_bits != 20) fail("V1000 PLL latched after %u bits, expected 20", v1k_pll_bits);
            v1k_pll_latched = v1k_pll_shift & 0xfffffu, v1k_pll_bits = 0, ++v1k_pll_latches;
            return 0;
        }
        if (list) run_list();
        switch (off & ~3u) {
        case 0x48: // Debug, Status (byte 0x4a)
            reg[V::kStatus] = static_cast<uint8_t>((held ? V::kStatusHeld : 0u) | (halted ? V::kStatusHalted : 0u) |
                                                   (running && !held ? V::kStatusInStall : 0u) | V::kStatusIdle | V::kStatusPixelIdle | V::kStatusFillIdle);
            break;
        case 0x40: // FIFOInFree, FIFOOutValid, MemEndian
            reg[V::kFifoInFree] = V::kFifoEntries;
            reg[V::kFifoOutValid] = static_cast<uint8_t>(std::min<size_t>(out.size(), 7));
            reg[V::kMemEndian] = static_cast<uint8_t>(endian);
            break;
        case V::kDmaCmdPtr: store(V::kDmaCmdPtr, stuck ? list_at | 1u : list_at & ~1u, 4); break;
        case V::kStateData: store(V::kStateData, state_index == V::kStateIr ? state_ir : 0u, 4); break;
        case V::kCrtcCtl:
            if (ddc_in) store(V::kCrtcCtl, (reg32(V::kCrtcCtl) & ~0xc0u) | ddc_in(), 4);
            break;
        case V::kCrtcStatus: store(V::kCrtcStatus, ++crtc_status_reads & 4u ? 0x400000u : 0u, 4); break; // vertical states change
        default: break;
        }
        uint32_t v = 0;
        for (uint32_t i = 0; i < n; ++i) v |= uint32_t{reg[off + i]} << 8 * i;
        return v;
    }
    void write(uint32_t off, uint32_t v, uint32_t n) {
        if (off + n > 256 || off % n) return fail("register write %x", off);
        if (list) run_list();
        if (off == V::kIntr && n >= 2) { // written bits clear
            reg[V::kIntr] = static_cast<uint8_t>(reg[V::kIntr] & ~v), reg[V::kIntr + 1] = static_cast<uint8_t>(reg[V::kIntr + 1] & ~(v >> 8));
            return;
        }
        if (off == V::kMemEndian) return set_endian(v & 3u);
        if (off == V::kDebug && n == 1) return debug(static_cast<uint8_t>(v));
        if (off == V::kStateIndex && n == 1) return (void)(state_index = v & 0xffu, reg[off] = static_cast<uint8_t>(v));
        if (off == V::kStateData && n == 4) {
            if (state_index != V::kStateIr) return fail("StateData write with StateIndex %x", state_index);
            if (!held) return fail("forced instruction %x without hold", v);
            state_ir = v;
            return;
        }
        if (off == V::kDmaCmdPtr && n == 4) {
            if (!(reg[V::kMode] & V::kModeDmaEn)) return fail("DMACmdPtr %x written without DMA_En", v);
            if (!running || held) return fail("command list %x while the microcode does not run", v);
            list = true, list_at = v | 1u;
            return;
        }
        if (off >= 0xb0 && off < 0xc0 && n == 1) return dac_write(off - 0xb0, v & 0xffu);
        if (is_v1000 && off == 0xc0 && n == 1) {
            v1k_pll_shift = (v1k_pll_shift << 1) | (v & 1u);
            ++v1k_pll_bits;
            return;
        }
        store(off, v, n);
        if (off == V::kCrtcCtl && ddc_out) ddc_out(v);
        if (off == V::kCrtcCtl) scanout = v & 0x1000u;
    }
    void dac_write(uint32_t r, uint32_t v) {
        dac[r] = static_cast<uint8_t>(v);
        if (r == 0) pal_at = v, pal_comp = 0, pal_val = 0;
        if (r != 1) return;
        pal_val = pal_val << 8 | v;
        if (++pal_comp == 3) palette[pal_at & 255u] = pal_val & 0xffffffu, pal_at = (pal_at + 1) & 255u, pal_comp = 0, pal_val = 0;
    }
    // Output FIFO pops through the FIFO window
    uint32_t pop_out() {
        if (out.empty()) return fail("output FIFO read while empty"), 0;
        const uint32_t v = out.front();
        out.pop_front();
        return v;
    }

    // --- the RISC ---
    void debug(uint8_t v) {
        const bool was_held = held;
        reg[V::kDebug] = static_cast<uint8_t>(v & ~V::kDebugStepRisc);
        if (v & V::kDebugSoftReset) {
            running = halted = stuck = false, held = v & V::kDebugHoldRisc, fifo.clear(), out.clear(), list = false;
            return;
        }
        held = v & V::kDebugHoldRisc;
        if (held && !was_held) paused = running;
        if (held && (v & V::kDebugStepRisc)) return paused = running = false, force(state_ir);
        if (was_held && !held && !paused) release();
    }
    uint32_t get(uint32_t i) {
        if (i && i < 32) fail("constant register %u read by a forced instruction", i);
        return i < 32 ? 0u : rf[i];
    }
    void set(uint32_t i, uint32_t v) {
        if (i >= 32) rf[i] = v;
        else if (i) fail("constant register %u written", i);
        if (i == V::kRiscFlag && (v & V::kFlagIcacheOff) == V::kFlagIcacheOff) flush_lines = 0;
        if (i == V::kRiscFlag && !(v & V::kFlagIcacheOff) && flush_lines >= 2 * V::kIcacheBytes / V::kIcacheLine) flushed = true;
    }
    void force(uint32_t w) {
        const uint32_t op = w >> 24, d = w >> 16 & 255u, s2 = w >> 8 & 255u, s1 = w & 255u;
        if (op < 0x20 && (op & 15u) != 14) {
            const uint32_t a = get(s2), b = op >> 4 ? get(s1) : s1;
            switch (op & 15u) {
            case 0: set(d, a + b); break;
            case 2: set(d, a & ~b); break;
            case 5: set(d, a | b); break;
            default: fail("forced ALU instruction %x", w);
            }
        } else if (op == V::kOpAddif) {
            set(d, get(s2) + (s1 << 16));
        } else if (op == V::kOpAddsl8) {
            set(d, get(s2) + (s1 << 8));
        } else if (op == V::kOpLi) {
            set(d, w & 0xffffu);
        } else if (op == V::kOpLui) {
            set(d, (w & 0xffffu) << 16);
        } else if (op == V::kOpJmp) {
            jump = (w & 0xffffffu) << 2;
            if ((rf[V::kRiscFlag] & V::kFlagIcacheOff) == V::kFlagIcacheOff && jump == flush_lines * V::kIcacheLine) ++flush_lines;
        } else {
            fail("forced instruction %x", w);
        }
    }
    // What the X driver's monitor leaves for the module's entry, checked against the image
    void release() {
        uint32_t entry = 0;
        bool ok = image.size() >= 52 && be32(&image[0]) == 0x7f454c46u;
        if (ok) {
            entry = be32(&image[24]);
            const uint32_t phoff = be32(&image[28]), phnum = image[44] << 8 | image[45];
            for (uint32_t i = 0; ok && i < phnum; ++i) {
                const uint8_t* ph = &image[phoff + 32 * i];
                if (be32(ph) != 1) continue;
                const uint32_t off = be32(ph + 4), pa = be32(ph + 12), fsz = be32(ph + 16);
                for (uint32_t j = 0; ok && j + 4 <= fsz; j += 4)
                    if (word(pa + j) != be32(&image[off + j])) ok = false, fail("module word at %x not loaded", pa + j);
            }
        }
        for (uint32_t i = 0; ok && i < V::kUcCtxBytes; i += 4)
            if (word(V::kUcCtx + i)) ok = false, fail("context block word %x not zero", V::kUcCtx + i);
        if (ok && word(V::kUcHalt) != (V::kOpHalt << 24 | 0x42)) ok = false, fail("no halt trap at the return address");
        if (ok && (rf[128] || rf[129] != V::kUcCtx || rf[V::kRiscSp] != V::kUcStack || rf[V::kRiscRa] != V::kUcHalt))
            ok = false, fail("entry registers %%129 %x, sp %x", rf[129], rf[V::kRiscSp]);
        if (ok && jump != entry) ok = false, fail("released at %x, the entry is %x", jump, entry);
        if (ok && !flushed) ok = false, fail("instruction cache not flushed after the load");
        if (ok && reg[V::kLowWaterMark] < 3) ok = false, fail("LowWaterMark %u below 3 for bus master lists", reg[V::kLowWaterMark]);
        running = ok, halted = !ok, flushed = false, prev = 0;
    }

    // --- command lists ---
    void run_list() {
        list = false;
        uint32_t ptr = list_at & ~1u;
        for (uint32_t n = 0; n < 64; ++n) {
            if (ptr & 0x3fffu) return fail("command list pairs at %x not on 16 KiB", ptr);
            const uint8_t* p = host ? host(ptr, 8) : nullptr;
            if (!p) return fail("command list pairs at %x outside DMA memory", ptr);
            const uint32_t addr = le32(p), len = le32(p + 4);
            if (len & V::kDmaLink) {
                if (!addr) {
                    ++lists, list_at = 0;
                    return parse();
                }
                ptr = addr;
                continue;
            }
            if (len & 3u) fail("byte swap %u of a list of command words", len & 3u);
            const uint32_t count = len >> 2 & 0x3fffffu;
            const uint8_t* w = host(addr, count * 4);
            if (!w || (addr & 3u)) return fail("list words at %x", addr);
            for (uint32_t i = 0; i < count; ++i) fifo.push_back(le32(w + 4 * i));
            words += count;
            // the next pair follows in the block
            const uint8_t* q = host(ptr + 8, 8);
            if (!q) return fail("pairs end at %x", ptr);
            const uint32_t naddr = le32(q), nlen = le32(q + 4);
            if (!(nlen & V::kDmaLink)) return fail("more than one transfer in a list at %x", ptr);
            if (!naddr) {
                ++lists, list_at = 0;
                return parse();
            }
            ptr = naddr;
        }
        fail("command list chain does not end");
    }

    // The words the microcode consumes, as many items as are complete
    void parse() {
        while (!fifo.empty() && running) {
            const uint32_t w = fifo.front();
            if (w != prev && (w & 0xff00u)) { // state write
                if (fifo.size() < 2) return;
                const uint32_t group = std::min(w >> 12 & 15u, 11u), shift = w >> 7 & 31u, idx = w & 0x7fu, v = fifo[1] << shift;
                fifo.pop_front(), fifo.pop_front(), ++states;
                if (group == 1 || group == 3) {
                    if (idx >= V::kPeRegs) return fail("spr field index %u (not modelled)", idx);
                    pe[idx] = v;
                } else if (group == 5) {
                    uv_scale[idx & 1u] = v;
                } else if (group == 6) {
                    uv_off[idx & 1u] = v;
                } else {
                    return fail("state group %u (2 jumps to 0, 7 runs away above index 39)", group);
                }
                continue;
            }
            const uint32_t c = (w == prev ? prev : w) & 0xffu, fmt = (w == prev ? prev : w) >> 16;
            if (c == V::kCmdTriangle) {
                if (fmt < 1 || fmt > 24) return halt_on("vertex format %u", fmt);
                const uint32_t n = V::vertex_words(fmt);
                if (fifo.size() < 1 + 3 * n) return; // the command or repeat word and three vertices
                fifo.pop_front();
                uint32_t v[3][11];
                for (auto& vert : v)
                    for (uint32_t i = 0; i < n; ++i) vert[i] = fifo.front(), fifo.pop_front();
                triangle(fmt, v);
            } else if (c == V::kCmdBlit) {
                if (fifo.size() < 4) return;
                fifo.pop_front();
                const uint32_t a = fifo[0], b = fifo[1], s = fifo[2];
                fifo.pop_front(), fifo.pop_front(), fifo.pop_front();
                blit(a >> 16, a & 0xffffu, b >> 16, b & 0xffffu, s >> 16, s & 0xffffu);
            } else if (c == V::kCmdSync) {
                fifo.pop_front(), out.push_back(w), ++syncs;
            } else if (c == 9 || c == 10 || c == V::kCmdClear) {
                return halt_on("command %u uses the Fill Engine, which locks up under scanout", c);
            } else {
                return halt_on("command %u is not one the driver may send", c);
            }
            prev = w;
        }
    }
    void halt_on(const char* f, uint32_t v) {
        fail(f, v);
        running = false, halted = true, fifo.clear();
    }

    // --- pixel engine ---
    static uint32_t fmt_cpp(uint32_t f) { return f == V::kFmt8888 ? 4 : f == V::kFmt565 || f == V::kFmt4444 || f == V::kFmt1555 ? 2 : 1; }
    static Rgba decode(uint32_t f, uint32_t p) {
        auto x5 = [](uint32_t v) { return static_cast<int>(v << 3 | v >> 2); };
        switch (f) {
        case V::kFmt8888: return {{int(p >> 16 & 255), int(p >> 8 & 255), int(p & 255), int(p >> 24)}};
        case V::kFmt565: return {{x5(p >> 11 & 31), int((p >> 5 & 63) << 2 | (p >> 9 & 3)), x5(p & 31), 255}};
        case V::kFmt1555: return {{x5(p >> 10 & 31), x5(p >> 5 & 31), x5(p & 31), p & 0x8000u ? 255 : 0}};
        case V::kFmt4444: return {{int((p >> 8 & 15) * 17), int((p >> 4 & 15) * 17), int((p & 15) * 17), int((p >> 12) * 17)}};
        case V::kFmt332: {
            const uint32_t r = p >> 5 & 7, g = p >> 2 & 7;
            return {{int(r << 5 | r << 2 | r >> 1), int(g << 5 | g << 2 | g >> 1), int((p & 3) * 85), 255}};
        }
        default: return {{0, 0, 0, 0}};
        }
    }
    // GL's rounding of colours 0..255 to the bits of the format; whether the engine rounds or truncates is an open question
    static uint32_t encode(uint32_t f, const double* c) {
        auto q = [&](int k, uint32_t max) { return static_cast<uint32_t>(std::lround(std::clamp(c[k], 0.0, 255.0) * max / 255)); };
        switch (f) {
        case V::kFmt8888: return q(3, 255) << 24 | q(0, 255) << 16 | q(1, 255) << 8 | q(2, 255);
        case V::kFmt565: return q(0, 31) << 11 | q(1, 63) << 5 | q(2, 31);
        case V::kFmt1555: return q(3, 1) << 15 | q(0, 31) << 10 | q(1, 31) << 5 | q(2, 31);
        case V::kFmt4444: return q(3, 15) << 12 | q(0, 15) << 8 | q(1, 15) << 4 | q(2, 15);
        case V::kFmt332: return q(0, 7) << 5 | q(1, 7) << 2 | q(2, 3);
        default: return 0;
        }
    }
    uint32_t pitch_of(uint32_t shift) { return V::stride_pitch(pe[V::kStride] >> shift & 0x7fu); }
    bool dst_ok() {
        const uint32_t f = pe[V::kDstFmt];
        if (f != V::kFmt8888 && f != V::kFmt565 && f != V::kFmt1555 && f != V::kFmt4444 && f != V::kFmt332) return fail("DstFmt %u", f), false;
        if (pe[V::kDstBase] & 3u) return fail("DstBase %x not word aligned", pe[V::kDstBase]), false;
        if ((pe[V::kScissorX] & 0xffffu) > V::kMaxCoord || (pe[V::kScissorY] & 0xffffu) > V::kMaxCoord) return fail("scissor beyond 2048"), false;
        if (pe[V::kDstMode] & V::kDither) return fail("dither"), false;
        return true;
    }
    bool in_scissor(int x, int y) {
        return x >= static_cast<int>(pe[V::kScissorX] >> 16) && x < static_cast<int>(pe[V::kScissorX] & 0xffffu) &&
               y >= static_cast<int>(pe[V::kScissorY] >> 16) && y < static_cast<int>(pe[V::kScissorY] & 0xffffu);
    }
    static double blend_factor(uint32_t code, bool dst, const double* s, const Rgba& d, int k, bool dst_alpha) {
        if (dst && (code <= 1 || code == 10 || code == 11)) code ^= 10; // SrcColor and DstColor swap places
        const double da = dst_alpha ? d.c[3] : 255;
        switch (code) {
        case 0: return d.c[k];
        case 1: return 255 - d.c[k];
        case 2: return s[3];
        case 3: return 255 - s[3];
        case 4: return da;
        case 5: return 255 - da;
        case 6: return 0;
        case 7: return 255;
        case 8: return k == 3 ? 255 : std::min(s[3], 255 - da);
        case 10: return s[k];
        case 11: return 255 - s[k];
        default: return 255;
        }
    }
    // One fragment of colour c (0..255) at pixel x, y with depth z (16 bit)
    void fragment(int x, int y, const double* c, uint32_t z) {
        const uint32_t mode = pe[V::kDstMode], f = pe[V::kDstFmt], cpp = fmt_cpp(f);
        if ((mode & V::kTranspReject) && static_cast<uint32_t>(std::lround(c[3])) <= pe[V::kAlphaThres]) return;
        const uint32_t zm = mode >> V::kZModeShift & 7u;
        const uint32_t za = pe[V::kZBase] + static_cast<uint32_t>(y) * pitch_of(16) + static_cast<uint32_t>(x) * 2;
        if (zm) {
            const uint32_t old = pixel(za, 2);
            const bool pass = zm == V::kZLess ? z < old : zm == V::kZEqual ? z == old : zm == V::kZLequal ? z <= old : zm == V::kZGreater ? z > old
                            : zm == V::kZNotEqual ? z != old : zm == V::kZGequal ? z >= old : false; // 7: never
            if (!pass) return;
        }
        if (mode & V::kZWrite) put_pixel(za, 2, z); // also without a read (spec ZBufWrMode)
        const uint32_t a = pe[V::kDstBase] + static_cast<uint32_t>(y) * pitch_of(8) + static_cast<uint32_t>(x) * cpp;
        const uint32_t old = pixel(a, cpp);
        uint32_t px;
        if (mode & V::kBlendEn) {
            const Rgba d = decode(f, old);
            const bool da = f == V::kFmt8888 || f == V::kFmt1555 || f == V::kFmt4444;
            double o[4];
            for (int k = 0; k < 4; ++k) {
                const double fs = blend_factor(mode >> V::kBlendSrcShift & 15u, false, c, d, k, da), fd = blend_factor(mode >> V::kBlendDstShift & 15u, true, c, d, k, da);
                o[k] = std::min(255.0, (c[k] * fs + d.c[k] * fd) / 255);
            }
            px = encode(f, o);
        } else {
            const uint32_t s = encode(f, c), rop = mode & 15u;
            px = 0;
            for (uint32_t b = 0; b < cpp * 8; ++b) px |= (rop >> ((s >> b & 1u) << 1 | (old >> b & 1u)) & 1u) << b;
        }
        const uint32_t pm = pe[V::kPMask] & (cpp == 4 ? ~0u : cpp == 2 ? 0xffffu : 0xffu);
        if (dbg && dbg(x, y)) printf("    old %x new %x mask %x mode %x\n", old, px, pm, mode);
        put_pixel(a, cpp, (px & pm) | (old & ~pm));
    }
    Rgba texel(int u, int v) {
        const uint32_t mode = pe[V::kSrcMode], fmt = (mode & 15u) ? mode & 15u : pe[V::kDstFmt], cpp = fmt_cpp(fmt);
        const int um = static_cast<int>(pe[V::kSrcMask] & 0x7ffu), vm = static_cast<int>(pe[V::kSrcMask] >> 16 & 0x7ffu);
        u = mode & V::kSrcUClamp ? std::clamp(u, 0, um) : u & um;
        v = mode & V::kSrcVClamp ? std::clamp(v, 0, vm) : v & vm;
        return decode(fmt, pixel(pe[V::kSrcBase] + static_cast<uint32_t>(v) * pitch_of(0) + static_cast<uint32_t>(u) * cpp, cpp));
    }
    // GL's texel centres; the hardware's are an open question (docs/VERITE.md)
    // The internal precision of the filter, texture and fog units is not known: one rounding at the end
    void sample(double u, double v, double* o) {
        if (!(pe[V::kSrcMode] & V::kSrcFilter)) {
            const Rgba t = texel(static_cast<int>(std::floor(u)), static_cast<int>(std::floor(v)));
            for (int k = 0; k < 4; ++k) o[k] = t.c[k];
            return;
        }
        u -= 0.5, v -= 0.5;
        const int iu = static_cast<int>(std::floor(u)), iv = static_cast<int>(std::floor(v));
        const double fu = u - iu, fv = v - iv;
        const Rgba t[4] = {texel(iu, iv), texel(iu + 1, iv), texel(iu, iv + 1), texel(iu + 1, iv + 1)};
        for (int k = 0; k < 4; ++k) o[k] = (t[0].c[k] * (1 - fu) + t[1].c[k] * fu) * (1 - fv) + (t[2].c[k] * (1 - fu) + t[3].c[k] * fu) * fv;
    }

    // Triangle command: vertices of format fmt, the setup of the microcode (B-tri.md) and the engines
    void triangle(uint32_t fmt, const uint32_t (*w)[11]) {
        ++triangles;
        if (!dst_ok()) return;
        const uint32_t attr = (fmt - 1) % 6, geom = (fmt - 1) / 6;
        struct Vert {
            double x, y, z, q, u, v, f, c[4];
        } vt[3];
        for (int k = 0; k < 3; ++k) {
            const uint32_t* p = w[k];
            uint32_t n = 0;
            Vert& o = vt[k];
            o = {0, 0, 0, 1, 0, 0, 255, {255, 255, 255, 255}};
            auto fx16 = [&](uint32_t word) { return static_cast<double>(f2i(as_float(word), 16)) / 65536.0; };
            if (attr == V::kK || attr == V::kKf) o.c[0] = fx16(p[n++]), o.c[1] = fx16(p[n++]), o.c[2] = fx16(p[n++]);
            if (attr == V::kKa || attr == V::kKaf) o.c[0] = fx16(p[n++]), o.c[3] = fx16(p[n++]), o.c[1] = fx16(p[n++]), o.c[2] = fx16(p[n++]);
            if (attr == V::kF || attr == V::kKf || attr == V::kKaf) o.f = fx16(p[n++]);
            for (int a = 0; a < 2; ++a) {
                const float c = as_float(p[n++]);
                if (!(std::fabs(c) < 32767.0f)) fail("vertex coordinate %d beyond the 16.16 range", static_cast<uint32_t>(c));
                (a ? o.y : o.x) = static_cast<double>((f2i(c, 16) + 0x800) & ~int64_t{0xfff}) / 65536.0; // to 1/16 pixel
            }
            if (geom == V::kXyz || geom == V::kXyzUvq) o.z = static_cast<double>(f2i(as_float(p[n++]), 11)) / 2048.0;
            if (geom == V::kXyUvq || geom == V::kXyzUvq) {
                const int64_t u = f2i(as_float(p[n++]), 16), v = f2i(as_float(p[n++]), 16), q = f2i(as_float(p[n++]), 24);
                if (q < 0 || q >= int64_t{128} << 24) fail("Q %x outside 0..128", static_cast<uint32_t>(q));
                o.u = static_cast<double>(((u * static_cast<int64_t>(uv_scale[0])) >> 16) + static_cast<int32_t>(uv_off[0])) / 65536.0;
                o.v = static_cast<double>(((v * static_cast<int64_t>(uv_scale[1])) >> 16) + static_cast<int32_t>(uv_off[1])) / 65536.0;
                o.q = static_cast<double>(q) / 16777216.0;
            }
        }
        const double area = (vt[1].x - vt[0].x) * (vt[2].y - vt[0].y) - (vt[2].x - vt[0].x) * (vt[1].y - vt[0].y);
        if (area == 0) return;
        // plane of a vertex attribute at pixel centres, which lie at integer coordinates
        auto plane = [&](auto get, double x, double y) {
            const double a0 = get(vt[0]), a1 = get(vt[1]), a2 = get(vt[2]);
            const double dx = ((a1 - a0) * (vt[2].y - vt[0].y) - (a2 - a0) * (vt[1].y - vt[0].y)) / area;
            const double dy = ((a2 - a0) * (vt[1].x - vt[0].x) - (a1 - a0) * (vt[2].x - vt[0].x)) / area;
            return a0 + (x - vt[0].x) * dx + (y - vt[0].y) * dy;
        };
        const bool tex = geom >= V::kXyUvq && (pe[V::kSrcMode] >> V::kSrcFuncShift & 7u);
        const uint32_t func = pe[V::kSrcMode] >> V::kSrcFuncShift & 7u;
        const double ymin = std::min({vt[0].y, vt[1].y, vt[2].y}), ymax = std::max({vt[0].y, vt[1].y, vt[2].y});
        // scan lines from the first pixel centre at or below the top to before the bottom, spans [ceil(left), ceil(right))
        for (int y = static_cast<int>(std::ceil(ymin)); y < std::ceil(ymax); ++y) {
            double xl = 1e30, xr = -1e30;
            for (int e = 0; e < 3; ++e) {
                const Vert &a = vt[e], &b = vt[(e + 1) % 3];
                if ((a.y <= y && b.y > y) || (b.y <= y && a.y > y)) {
                    const double x = a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y);
                    xl = std::min(xl, x), xr = std::max(xr, x);
                }
            }
            for (int x = static_cast<int>(std::ceil(xl)); x < std::ceil(xr); ++x) {
                if (!in_scissor(x, y)) continue;
                double cf[4];
                // 16.16 colours to the end, where they are rounded (the engine's precision is an open question)
                for (int k = 0; k < 4; ++k) cf[k] = std::clamp(plane([k](const Vert& o) { return o.c[k]; }, x, y), 0.0, 255.0);
                if (tex) {
                    const double q = plane([](const Vert& o) { return o.q; }, x, y);
                    const double u = plane([](const Vert& o) { return o.u * o.q; }, x, y) / q, v = plane([](const Vert& o) { return o.v * o.q; }, x, y) / q;
                    double t[4];
                    sample(u, v, t);
                    for (int k = 0; k < 4; ++k)
                        cf[k] = func == V::kFuncReplace ? t[k] : func == V::kFuncModulate ? cf[k] * t[k] / 255 : k < 3 ? (cf[k] * (255 - t[3]) + t[k] * t[3]) / 255 : cf[k];
                }
                if (pe[V::kDstMode] & V::kFogEn) {
                    const double fog = std::clamp(plane([](const Vert& o) { return o.f; }, x, y), 0.0, 255.0);
                    const uint32_t fc = pe[V::kFogColor];
                    for (int k = 0; k < 3; ++k) cf[k] = (cf[k] * fog + static_cast<double>(fc >> (16 - 8 * k) & 255u) * (255 - fog)) / 255;
                }

                const double z = std::clamp(plane([](const Vert& o) { return o.z; }, x, y), 0.0, 65535.0);
                if (dbg && dbg(x, y)) {
                    printf("  model %d,%d: rgba %.2f %.2f %.2f %.2f z %.2f, SrcMode %x thres %u\n", x, y, cf[0], cf[1], cf[2], cf[3], z, pe[V::kSrcMode], pe[V::kAlphaThres]);
                    for (const Vert& o : vt) printf("    vertex %.4f %.4f z %.1f rgba %.2f %.2f %.2f %.2f\n", o.x, o.y, o.z, o.c[0], o.c[1], o.c[2], o.c[3]);
                }
                fragment(x, y, cf, static_cast<uint32_t>(z));
            }
        }
    }

    // Next_Bitblt in the microcode's order (D-pixel.md): bottom up if the source is above, right to left on one row
    void blit(uint32_t dx, uint32_t dy, uint32_t w, uint32_t h, uint32_t sx, uint32_t sy) {
        ++blits;
        if (!dst_ok()) return;
        const uint32_t mode = pe[V::kSrcMode];
        if ((pe[V::kSrcMask] & 0x07ff07ffu) != 0x07ff07ffu || (mode & (V::kSrcUClamp | V::kSrcVClamp)) || (mode & 15u) ||
            (mode >> V::kSrcFuncShift & 7u) != V::kFuncReplace)
            return fail("Next_Bitblt needs full masks, no clamps, the destination format and Replace (SrcMode %x)", mode);
        if (pe[V::kDstMode] & (V::kBlendEn | V::kTranspReject | V::kZWrite | V::kFogEn | 0xf000u)) return fail("Next_Bitblt with DstMode %x", pe[V::kDstMode]);
        const uint32_t f = pe[V::kDstFmt], cpp = fmt_cpp(f);
        const bool up = sy < dy, left = sy == dy && sx < dx;
        for (uint32_t j = 0; j < h; ++j) {
            const uint32_t r = up ? h - 1 - j : j;
            for (uint32_t i = 0; i < w; ++i) {
                const uint32_t c = left ? w - 1 - i : i;
                const int x = static_cast<int>(dx + c), y = static_cast<int>(dy + r);
                if (!in_scissor(x, y)) continue;
                const uint32_t u = (sx + c) & 0x7ffu, v = (sy + r) & 0x7ffu;
                const uint32_t s = pixel(pe[V::kSrcBase] + v * pitch_of(0) + u * cpp, cpp);
                const uint32_t a = pe[V::kDstBase] + static_cast<uint32_t>(y) * pitch_of(8) + static_cast<uint32_t>(x) * cpp, old = pixel(a, cpp);
                const uint32_t rop = pe[V::kDstMode] & 15u;
                uint32_t px = 0;
                for (uint32_t b = 0; b < cpp * 8; ++b) px |= (rop >> ((s >> b & 1u) << 1 | (old >> b & 1u)) & 1u) << b;
                const uint32_t pm = pe[V::kPMask] & (cpp == 4 ? ~0u : cpp == 2 ? 0xffffu : 0xffu);
                put_pixel(a, cpp, (px & pm) | (old & ~pm));
            }
        }
    }
};

} // namespace emu
