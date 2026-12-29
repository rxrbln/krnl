// vrtl: the VGA's picture in the graphics modes, from its registers and memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vga.h"

#include "vm.h"

namespace vrtl {

using namespace hw;

uint32_t Vga::color(uint8_t i) const {
    const uint8_t* c = _dac[i & _dac_mask];
    auto wide = [this](uint8_t v) { return static_cast<uint32_t>(_dac_bits == 8 ? v : v << 2 | v >> 4); };
    return wide(c[0]) << 16 | wide(c[1]) << 8 | wide(c[2]);
}

const uint32_t (&Vga::dac_rgb() const)[256] {
    if (_dac_dirty) {
        for (uint32_t i = 0; i < 256; ++i) _dac_rgb[i] = color(static_cast<uint8_t>(i));
        _dac_dirty = false;
    }
    return _dac_rgb;
}

uint32_t Vga::palette(uint32_t attribute) const {
    const uint32_t p = _attr[attribute & _attr[kVgaAttrPlanes] & 15u] & 0x3Fu, select = _attr[kVgaAttrSelect];
    return color(static_cast<uint8_t>(_attr[kVgaAttrMode] & kVgaAttrSelect54 ? (p & 15u) | (select & 15u) << 4 : p | (select & 0x0Cu) << 4));
}

uint32_t Vga::base() const {
    constexpr uint32_t kBases[] = {0xA0000, 0xA0000, 0xB0000, 0xB8000};
    return kBases[_gc[kVgaGcMisc] >> 2 & 3u];
}

uint32_t Vga::shift() const { return _crtc[kVgaCrtcUnderline] & kVgaCrtcDwords ? 2 : _crtc[kVgaCrtcMode] & kVgaCrtcBytes ? 0 : 1; }

// Row y of the picture has step lines of the screen, and a row of memory scans of those after doubling. Below the split
// the screen starts again at address 0.
Vga::Row Vga::row(uint32_t y, uint32_t step, uint32_t scans) const {
    const uint32_t compare = _crtc[kVgaCrtcCompare] | (_crtc[kVgaCrtcOverflow] & 0x10u) << 4 | (_crtc[kVgaCrtcMaxScan] & 0x40u) << 3, line = y * step;
    const bool split = line > compare;
    const uint32_t n = split ? (line - compare - 1u) / step : y + (_latched_preset & 0x1Fu) % scans;
    const bool pans = !split || !(_attr[kVgaAttrMode] & kVgaAttrPanTop);
    return {(split ? 0 : _latched_start) + (pans ? (_latched_preset >> 5 & 3u) : 0) + n / scans * _crtc[kVgaCrtcOffset] * 2u, n % scans, pans ? _latched_pan & 15u : 0};
}

// The CGA's memory: even and odd lines apart, two pixels or one in a bit pair
void Vga::render_cga(Vm& vm, Picture& p) const {
    const uint32_t bits = _gc[kVgaGcMode] & kVgaGcShift2 ? 2 : 1, each = 8 / bits, s = shift();
    p.width = (_crtc[kVgaCrtcColumns] + 1u) * 8u, p.sy = doubled(), p.height = lines() / p.sy;
    p.pixels.resize(size_t{p.width} * p.height);
    uint32_t colors[4], *to = p.pixels.data();
    for (uint32_t i = 0; i < 4; ++i) colors[i] = palette(i);
    const uint8_t* const mem = vm.at(base(), 0x4000u);
    if (!mem) {
        p.pixels.assign(p.pixels.size(), colors[0]);
        return;
    }
    const uint32_t sc = scans(), mask = (1u << bits) - 1u;
    for (uint32_t y = 0; y < p.height; ++y) {
        const Row r = row(y, p.sy, sc);
        const uint8_t* const bank = mem + (r.scan & 1u) * 0x2000u;
        for (uint32_t x = 0; x < p.width; ++x) {
            const uint8_t b = bank[(((r.address + x / 8u) << s) + x % 8u / each) & 0x1FFFu];
            *to++ = colors[b >> (8u - bits - x % each * bits) & mask];
        }
    }
}

namespace {

constexpr uint32_t spread_byte(uint32_t b) {
    return ((b & 0x80u) << 21) | ((b & 0x40u) << 18) | ((b & 0x20u) << 15) | ((b & 0x10u) << 12) |
           ((b & 0x08u) << 9) | ((b & 0x04u) << 6) | ((b & 0x02u) << 3) | (b & 0x01u);
}

constexpr struct ByteSpreadTable {
    uint32_t v[256]{};
    constexpr ByteSpreadTable() {
        for (uint32_t i = 0; i < 256u; ++i) v[i] = spread_byte(i);
    }
} kByteSpread{};

} // namespace

void Vga::render_16(Picture& p, uint64_t dirty_bands) const {
    const uint32_t w = (_crtc[kVgaCrtcColumns] + 1u) * 8u, sy = doubled() * scans(), h = lines() / sy;
    const size_t npix = size_t{w} * h;
    if (p.width != w || p.height != h || p.format != abi::Fmt2d::kXrgb8888 || p.pixels.size() != npix) dirty_bands = ~0ull;
    p.width = w, p.sy = sy, p.height = h;
    if (p.pixels.size() != npix) p.pixels.resize(npix);
    if (!h) return;
    uint32_t colors[16];
    for (uint32_t i = 0; i < 16; ++i) colors[i] = palette(i);
    const uint32_t s = shift(), cmask = static_cast<uint32_t>(_cells.size()) - 1u;
    const uint32_t* const cell_data = _cells.data();
    const uint32_t compare = _crtc[kVgaCrtcCompare] | (_crtc[kVgaCrtcOverflow] & 0x10u) << 4 | (_crtc[kVgaCrtcMaxScan] & 0x40u) << 3;
    const uint32_t step = p.sy, pitch = static_cast<uint32_t>(_crtc[kVgaCrtcOffset]) * 2u;
    const uint32_t byte_pan = static_cast<uint32_t>(_latched_preset >> 5 & 3u);
    const uint32_t top_pan = _latched_pan & 7u;
    const bool split_pans = !(_attr[kVgaAttrMode] & kVgaAttrPanTop);
    const bool may_split = (h - 1u) * step > compare;
    const uint32_t band_h = (h + 63u) >> 6;
    auto render_rows = [&](uint32_t y0, uint32_t y1) {
        uint32_t* to = p.pixels.data() + size_t{y0} * w;
        uint32_t top_addr = _latched_start + byte_pan + y0 * pitch;
        for (uint32_t y = y0; y < y1; ++y, top_addr += pitch) {
            uint32_t addr = top_addr, pan = top_pan;
            if (may_split) {
                const uint32_t line = y * step;
                if (line > compare) {
                    const uint32_t n = (line - compare - 1u) / step;
                    addr = (split_pans ? byte_pan : 0u) + n * pitch;
                    pan = split_pans ? top_pan : 0u;
                }
            }
            uint32_t col = 0, rem = w;
            if (pan) {
                const uint32_t cell = cell_data[(addr << s) & cmask];
                const uint32_t idx = kByteSpread.v[cell & 0xFFu] | (kByteSpread.v[(cell >> 8) & 0xFFu] << 1) |
                                     (kByteSpread.v[(cell >> 16) & 0xFFu] << 2) | (kByteSpread.v[cell >> 24] << 3);
                const uint32_t lead = 8u - pan < rem ? 8u - pan : rem;
                for (uint32_t b = pan; b < pan + lead; ++b)
                    *to++ = colors[(idx >> ((7u - b) * 4u)) & 15u];
                rem -= lead, col = 1u;
            }
            const uint32_t n8 = rem >> 3;
            if (s == 0 && n8 <= _cells.size() - ((addr + col) & cmask)) {
                const uint32_t* const src = cell_data + ((addr + col) & cmask);
                const uint32_t c0 = colors[0];
                for (uint32_t k = 0; k < n8; ++k, to += 8u) {
                    const uint32_t cell = src[k];
                    if (cell == 0u) {
                        to[0] = to[1] = to[2] = to[3] = to[4] = to[5] = to[6] = to[7] = c0;
                        continue;
                    }
                    const uint32_t idx = kByteSpread.v[cell & 0xFFu] | (kByteSpread.v[(cell >> 8) & 0xFFu] << 1) |
                                         (kByteSpread.v[(cell >> 16) & 0xFFu] << 2) | (kByteSpread.v[cell >> 24] << 3);
                    to[0] = colors[idx >> 28];
                    to[1] = colors[(idx >> 24) & 15u];
                    to[2] = colors[(idx >> 20) & 15u];
                    to[3] = colors[(idx >> 16) & 15u];
                    to[4] = colors[(idx >> 12) & 15u];
                    to[5] = colors[(idx >> 8) & 15u];
                    to[6] = colors[(idx >> 4) & 15u];
                    to[7] = colors[idx & 15u];
                }
                rem &= 7u, col += n8;
            } else {
                while (rem >= 8u) {
                    const uint32_t cell = cell_data[((addr + col) << s) & cmask];
                    if (cell == 0u) {
                        to[0] = to[1] = to[2] = to[3] = to[4] = to[5] = to[6] = to[7] = colors[0];
                    } else {
                        const uint32_t idx = kByteSpread.v[cell & 0xFFu] | (kByteSpread.v[(cell >> 8) & 0xFFu] << 1) |
                                             (kByteSpread.v[(cell >> 16) & 0xFFu] << 2) | (kByteSpread.v[cell >> 24] << 3);
                        to[0] = colors[idx >> 28];
                        to[1] = colors[(idx >> 24) & 15u];
                        to[2] = colors[(idx >> 20) & 15u];
                        to[3] = colors[(idx >> 16) & 15u];
                        to[4] = colors[(idx >> 12) & 15u];
                        to[5] = colors[(idx >> 8) & 15u];
                        to[6] = colors[(idx >> 4) & 15u];
                        to[7] = colors[idx & 15u];
                    }
                    to += 8u, rem -= 8u, ++col;
                }
            }
            if (rem) {
                const uint32_t cell = cell_data[((addr + col) << s) & cmask];
                const uint32_t idx = kByteSpread.v[cell & 0xFFu] | (kByteSpread.v[(cell >> 8) & 0xFFu] << 1) |
                                     (kByteSpread.v[(cell >> 16) & 0xFFu] << 2) | (kByteSpread.v[cell >> 24] << 3);
                for (uint32_t b = 0; b < rem; ++b)
                    *to++ = colors[(idx >> ((7u - b) * 4u)) & 15u];
            }
        }
    };
    if (dirty_bands == ~0ull) {
        render_rows(0u, h);
        return;
    }
    for (uint64_t rem = dirty_bands; rem;) {
        const uint32_t b0 = static_cast<uint32_t>(__builtin_ctzll(rem));
        const uint64_t shifted = rem >> b0;
        const uint32_t run = (shifted == ~0ull) ? (64u - b0) : static_cast<uint32_t>(__builtin_ctzll(~shifted));
        rem &= (b0 + run >= 64u) ? 0ull : ~(((uint64_t{1} << run) - 1u) << b0);
        const uint32_t y0 = b0 * band_h;
        if (y0 >= h) break;
        const uint32_t y1 = (b0 + run) * band_h < h ? (b0 + run) * band_h : h;
        render_rows(y0, y1);
    }
}

// Four pixels at an address, one in each plane: mode 13h, and mode X without chain 4
void Vga::render_256(Vm& vm, Picture& p, uint64_t dirty_bands) const {
    const uint32_t w = (_crtc[kVgaCrtcColumns] + 1u) * 4u, sy = doubled() * scans(), h = lines() / sy;
    const size_t npix = size_t{w} * h;
    if (p.width != w || p.height != h || p.format != abi::Fmt2d::kXrgb8888 || p.pixels.size() != npix) dirty_bands = ~0ull;
    p.width = w, p.sy = sy, p.height = h;
    if (p.pixels.size() != npix) p.pixels.resize(npix);
    if (!h) return;
    const uint32_t (&colors)[256] = dac_rgb();
    const uint8_t* const linear = view() == View::kChained ? vm.at(kWindow, kPlane) : nullptr;
    const uint32_t s = shift(), cmask = static_cast<uint32_t>(_cells.size()) - 1u;
    const uint32_t* const cell_data = _cells.data();
    const uint32_t compare = _crtc[kVgaCrtcCompare] | (_crtc[kVgaCrtcOverflow] & 0x10u) << 4 | (_crtc[kVgaCrtcMaxScan] & 0x40u) << 3;
    const uint32_t step = p.sy, pitch = static_cast<uint32_t>(_crtc[kVgaCrtcOffset]) * 2u;
    const uint32_t byte_pan = static_cast<uint32_t>(_latched_preset >> 5 & 3u);
    const uint32_t top_x0 = (_latched_pan & 15u) / 2u;
    const bool split_pans = !(_attr[kVgaAttrMode] & kVgaAttrPanTop);
    const bool may_split = (h - 1u) * step > compare;
    const uint32_t band_h = (h + 63u) >> 6;
    auto render_rows = [&](uint32_t y0, uint32_t y1) {
        uint32_t* to = p.pixels.data() + size_t{y0} * w;
        uint32_t top_addr = _latched_start + byte_pan + y0 * pitch;
        for (uint32_t y = y0; y < y1; ++y, top_addr += pitch) {
            uint32_t addr = top_addr, x0 = top_x0;
            if (may_split) {
                const uint32_t line = y * step;
                if (line > compare) {
                    const uint32_t n = (line - compare - 1u) / step;
                    addr = (split_pans ? byte_pan : 0u) + n * pitch;
                    x0 = split_pans ? top_x0 : 0u;
                }
            }
            if (!linear && s == 0) {
                // Mode X fast path (also handles smooth horizontal panning x0 != 0).
                uint32_t idx = (addr + (x0 >> 2)) & cmask;
                uint32_t rem = w;
                const uint32_t lead_off = x0 & 3u;
                if (lead_off) {
                    const uint32_t c = cell_data[idx];
                    const uint32_t lead = 4u - lead_off < rem ? 4u - lead_off : rem;
                    for (uint32_t k = 0; k < lead; ++k) *to++ = colors[(c >> ((lead_off + k) * 8u)) & 0xFFu];
                    rem -= lead;
                    idx = (idx + 1u) & cmask;
                }
                const uint32_t n4 = rem >> 2;
                if (n4 <= _cells.size() - idx) {
                    const uint32_t* src = cell_data + idx;
                    uint32_t k = 0;
                    for (; k + 2u <= n4; k += 2u, to += 8u) {
                        const uint32_t c0 = src[k], c1 = src[k + 1u];
                        to[0] = colors[c0 & 0xFFu];
                        to[1] = colors[(c0 >> 8) & 0xFFu];
                        to[2] = colors[(c0 >> 16) & 0xFFu];
                        to[3] = colors[c0 >> 24];
                        to[4] = colors[c1 & 0xFFu];
                        to[5] = colors[(c1 >> 8) & 0xFFu];
                        to[6] = colors[(c1 >> 16) & 0xFFu];
                        to[7] = colors[c1 >> 24];
                    }
                    for (; k < n4; ++k, to += 4u) {
                        const uint32_t c = src[k];
                        to[0] = colors[c & 0xFFu];
                        to[1] = colors[(c >> 8) & 0xFFu];
                        to[2] = colors[(c >> 16) & 0xFFu];
                        to[3] = colors[c >> 24];
                    }
                    idx = (idx + n4) & cmask;
                } else {
                    for (uint32_t k = n4; k; --k, idx = (idx + 1u) & cmask, to += 4u) {
                        const uint32_t c = cell_data[idx];
                        to[0] = colors[c & 0xFFu];
                        to[1] = colors[(c >> 8) & 0xFFu];
                        to[2] = colors[(c >> 16) & 0xFFu];
                        to[3] = colors[c >> 24];
                    }
                }
                if (const uint32_t tail = rem & 3u) {
                    const uint32_t c = cell_data[idx];
                    for (uint32_t k = 0; k < tail; ++k) *to++ = colors[(c >> (k * 8u)) & 0xFFu];
                }
                continue;
            }
            if (linear && s == 2) {
                const uint32_t start_off = ((addr << 2) + x0) & 0xFFFFu;
                if (start_off + w <= kPlane) {
                    // Mode 13h fast path: sequential linear framebuffer lookup (including smooth horizontal pan).
                    const uint8_t* const src = linear + start_off;
                    uint32_t x = 0;
                    for (; x + 4u <= w; x += 4u, to += 4u) {
                        to[0] = colors[src[x]];
                        to[1] = colors[src[x + 1u]];
                        to[2] = colors[src[x + 2u]];
                        to[3] = colors[src[x + 3u]];
                    }
                    for (; x < w; ++x) *to++ = colors[src[x]];
                    continue;
                }
            }
            for (uint32_t x = x0, end = x + w; x < end; ++x) {
                const uint32_t at = cells((addr + x / 4u) << s);
                *to++ = colors[linear ? linear[(at & 0xFFFCu) + x % 4u] : cell_data[at] >> x % 4u * 8u & 0xFFu];
            }
        }
    };
    if (dirty_bands == ~0ull) {
        render_rows(0u, h);
        return;
    }
    for (uint64_t rem = dirty_bands; rem;) {
        const uint32_t b0 = static_cast<uint32_t>(__builtin_ctzll(rem));
        const uint64_t shifted = rem >> b0;
        const uint32_t run = (shifted == ~0ull) ? (64u - b0) : static_cast<uint32_t>(__builtin_ctzll(~shifted));
        rem &= (b0 + run >= 64u) ? 0ull : ~(((uint64_t{1} << run) - 1u) << b0);
        const uint32_t y0 = b0 * band_h;
        if (y0 >= h) break;
        const uint32_t y1 = (b0 + run) * band_h < h ? (b0 + run) * band_h : h;
        render_rows(y0, y1);
    }
}

namespace {

uint64_t mix_bytes(uint64_t h, const void* data, size_t len) {
    const uint8_t* p = static_cast<const uint8_t*>(data);
    if constexpr (sizeof(uintptr_t) < 8) {
        // Native 32-bit mixing avoids software 64-bit multiplies on 32-bit CPUs (e.g. Atom Z530).
        uint32_t lo = static_cast<uint32_t>(h), hi = static_cast<uint32_t>(h >> 32);
        while (len >= 8) {
            uint32_t w0, w1;
            __builtin_memcpy(&w0, p, 4);
            __builtin_memcpy(&w1, p + 4, 4);
            lo = (lo ^ w0) * 0x9E3779B1u;
            hi = (hi ^ w1) * 0x85EBCA77u;
            p += 8, len -= 8;
        }
        if (len >= 4) {
            uint32_t w0;
            __builtin_memcpy(&w0, p, 4);
            lo = (lo ^ w0) * 0x9E3779B1u;
            p += 4, len -= 4;
        }
        if (len) {
            uint32_t w = 0;
            __builtin_memcpy(&w, p, len);
            hi = (hi ^ w) * 0x85EBCA77u;
        }
        return static_cast<uint64_t>(hi ^ (hi >> 16)) << 32 | (lo ^ (lo >> 16));
    }
    constexpr uint64_t kMul1 = 0x9E3779B97F4A7C15ull;
    constexpr uint64_t kMul2 = 0xBF58476D1CE4E5B9ull;
    uint64_t h0 = h, h1 = h ^ 0x94D049BB133111EBull;
    while (len >= 32) {
        uint64_t w0, w1, w2, w3;
        __builtin_memcpy(&w0, p, 8);
        __builtin_memcpy(&w1, p + 8, 8);
        __builtin_memcpy(&w2, p + 16, 8);
        __builtin_memcpy(&w3, p + 24, 8);
        h0 = (h0 ^ w0) * kMul1;
        h1 = (h1 ^ w1) * kMul2;
        h0 = (h0 ^ w2) * kMul1;
        h1 = (h1 ^ w3) * kMul2;
        p += 32, len -= 32;
    }
    h = (h0 ^ (h0 >> 32)) ^ ((h1 ^ (h1 >> 32)) * kMul1);
    while (len >= 8) {
        uint64_t w;
        __builtin_memcpy(&w, p, 8);
        h = (h ^ w) * kMul1;
        h ^= h >> 32;
        p += 8, len -= 8;
    }
    if (len) {
        uint64_t w = 0;
        __builtin_memcpy(&w, p, len);
        h = (h ^ w) * kMul1;
        h ^= h >> 32;
    }
    return h;
}

} // namespace

uint32_t Vga::blink_step(uint64_t now) const {
    constexpr uint64_t kBlinkNs = 266'000'000ull;
    if (_blink_base == 0u || now < _blink_base) {
        _blink_base = now;
        return _blink_tick;
    }
    uint64_t d = now - _blink_base;
    if (__builtin_expect(d < kBlinkNs, 1)) return _blink_tick;
    if (__builtin_expect(d < kBlinkNs * 4u, 1)) {
        do {
            _blink_base += kBlinkNs;
            ++_blink_tick;
            d -= kBlinkNs;
        } while (d >= kBlinkNs);
        return _blink_tick;
    }
    // Large jump (> ~1 s): floor(2^48 / 266000000) = 1058176, zero 64-bit divisions.
    constexpr uint32_t kBlinkRcpQ48 = 1'058'176u;
    const uint64_t steps = (d >> 48) * kBlinkRcpQ48 + ((((d >> 16) & 0xFFFFFFFFull) * kBlinkRcpQ48) >> 32);
    _blink_tick += static_cast<uint32_t>(steps);
    _blink_base += steps * kBlinkNs;
    while (now >= _blink_base + kBlinkNs) {
        _blink_base += kBlinkNs;
        ++_blink_tick;
    }
    return _blink_tick;
}

uint64_t Vga::reg_fingerprint() const {
    uint64_t h = 0xCBF29CE484222325ull;
    uint8_t crtc_eff[kVgaCrtcRegs];
    __builtin_memcpy(crtc_eff, _crtc, sizeof(crtc_eff));
    crtc_eff[kVgaCrtcPreset] = _latched_preset;
    crtc_eff[kVgaCrtcStartHigh] = static_cast<uint8_t>(_latched_start >> 8);
    crtc_eff[kVgaCrtcStartLow] = static_cast<uint8_t>(_latched_start);
    uint8_t attr_eff[kVgaAttrRegs];
    __builtin_memcpy(attr_eff, _attr, sizeof(attr_eff));
    attr_eff[kVgaAttrPan] = _latched_pan;
    // Only scanout-affecting Sequencer and Graphics Controller bits participate in the display fingerprint;
    // drawing registers (Seq Map Mask, GC Set/Reset, Rotate, Read Map, Write/Read Mode, Bit Mask) do not.
    const uint8_t seq_gc_eff[8] = {
        _seq[kVgaSeqClock],
        _seq[kVgaSeqFont],
        static_cast<uint8_t>(_seq[kVgaSeqMemory] & kVgaSeqChain4),
        static_cast<uint8_t>(_gc[kVgaGcMode] & (kVgaGcShift2 | kVgaGcShift256)),
        _gc[kVgaGcMisc],
        0u, 0u, 0u,
    };
    h = mix_bytes(h, seq_gc_eff, sizeof(seq_gc_eff));
    h = mix_bytes(h, crtc_eff, sizeof(crtc_eff));
    h = mix_bytes(h, attr_eff, sizeof(attr_eff));
    h = mix_bytes(h, _dac, sizeof(_dac));
    const uint32_t meta[4] = {_dac_mask, _dac_bits, _latched_start >> 16, _bank};
    return mix_bytes(h, meta, sizeof(meta));
}

uint64_t Vga::fingerprint(Vm& vm, uint64_t now, uint64_t reg_h) const {
    uint64_t h = reg_h;
    if (const VbeMode* const m = _vbe.mode()) {
        const uint32_t vbe_meta[3] = {m->number, _vbe.pitch(), _vbe.start()};
        h = mix_bytes(h, vbe_meta, sizeof(vbe_meta));
        if (const uint8_t* const host = _vbe.memory().host) {
            const uint32_t row_bytes = m->width * m->bytes(), pitch = _vbe.pitch(), start = _vbe.start();
            for (uint32_t y = 0; y < m->height; ++y) h = mix_bytes(h, host + start + size_t{y} * pitch, row_bytes);
        }
        return h;
    }
    if (!graphics()) {
        const uint32_t blink = blink_step(now);
        const bool blinks = _attr[kVgaAttrMode] & kVgaAttrBlink;
        const bool cursor_on = !(_crtc[kVgaCrtcCursorStart] & kVgaCrtcCursorOff);
        const uint32_t phase = static_cast<uint32_t>((cursor_on ? (blink & 1u) : 0u) | (blinks ? (blink & 2u) : 0u));
        h = mix_bytes(h, &phase, sizeof(phase));
        if (const uint8_t* const mem = vm.at(base(), 0x8000u)) h = mix_bytes(h, mem, 0x8000u);
    } else if (_gc[kVgaGcMode] & kVgaGcShift256) {
        if (view() == View::kChained) {
            if (const uint8_t* const mem = vm.at(kWindow, kPlane)) h = mix_bytes(h, mem, kPlane);
        } else {
            h = mix_bytes(h, _cells.data(), _cells.size() * sizeof(uint32_t));
        }
    } else if (_crtc[kVgaCrtcMode] & kVgaCrtcNoCga) {
        h = mix_bytes(h, _cells.data(), _cells.size() * sizeof(uint32_t));
    } else {
        if (const uint8_t* const mem = vm.at(base(), 0x4000u)) h = mix_bytes(h, mem, 0x4000u);
    }
    return h;
}

uint64_t Vga::scan_dirty_bands(Vm& vm, uint64_t now, uint64_t reg_h) const {
    if (_vbe.mode()) return _vbe.scan_dirty_bands(reg_h);
    const bool init = !_band_hashes_valid || reg_h != _last_reg_hash;
    uint64_t dirty = init ? ~0ull : 0ull;

    if (!graphics()) {
        const uint32_t blink = blink_step(now);
        const bool blinks = _attr[kVgaAttrMode] & kVgaAttrBlink;
        const bool cursor_on = !(_crtc[kVgaCrtcCursorStart] & kVgaCrtcCursorOff);
        const uint32_t cur_phase = cursor_on ? (blink & 1u) : 0u;
        const uint32_t blink_phase = blinks ? (blink & 2u) : 0u;
        const uint8_t* const mem = vm.at(base(), 0x8000u);
        if (!mem) return init ? ~0ull : 0ull;
        const uint32_t cols = _crtc[kVgaCrtcColumns] + 1u;
        const uint32_t h = lines() / doubled();
        const uint32_t sc = scans();
        const uint32_t rows = sc ? h / sc : 0u;
        const uint32_t band_h = h ? ((h + 63u) >> 6) : 1u;
        const uint32_t cursor = static_cast<uint32_t>(_crtc[kVgaCrtcCursorHigh]) << 8 | _crtc[kVgaCrtcCursorLow];
        const uint32_t start_cell = _latched_start;
        for (uint32_t b = 0; b < 64u; ++b) {
            const uint32_t y0 = b * band_h;
            if (y0 >= h) break;
            const uint32_t y1 = y0 + band_h < h ? y0 + band_h : h;
            const uint32_t r0 = sc ? y0 / sc : 0u;
            const uint32_t r1 = sc ? ((y1 - 1u) / sc + 1u) : 0u;
            uint64_t bh = 0xCBF29CE484222325ull ^ b;
            bool band_has_blink = false;
            for (uint32_t r = r0; r < r1 && r < rows; ++r) {
                const uint32_t row_cell = (start_cell + r * cols) & 0x3FFFu;
                const uint32_t row_off = row_cell * 2u;
                const uint32_t bytes = cols * 2u;
                if (row_off + bytes <= 0x8000u) {
                    bh = mix_bytes(bh, mem + row_off, bytes);
                    if (blinks && !band_has_blink) {
                        for (uint32_t c = 0; c < cols; ++c) {
                            if (mem[row_off + c * 2u + 1u] & 0x80u) { band_has_blink = true; break; }
                        }
                    }
                } else {
                    bh = mix_bytes(bh, mem, 0x8000u);
                    if (blinks) band_has_blink = true;
                }
                if (cursor_on && cursor >= row_cell && cursor < row_cell + cols) {
                    bh = mix_bytes(bh, &cur_phase, sizeof(cur_phase));
                }
            }
            if (band_has_blink) bh = mix_bytes(bh, &blink_phase, sizeof(blink_phase));
            if (init || bh != _band_hashes[b]) {
                _band_hashes[b] = bh;
                dirty |= uint64_t{1} << b;
            }
        }
        _band_hashes_valid = true;
        return dirty;
    }

    const uint32_t step = doubled() * scans();
    const uint32_t h = step ? lines() / step : 0u;
    if (!h) return init ? ~0ull : 0ull;
    const uint32_t band_h = (h + 63u) >> 6;
    const uint32_t pitch = static_cast<uint32_t>(_crtc[kVgaCrtcOffset]) * 2u;
    const uint32_t compare = _crtc[kVgaCrtcCompare] | (_crtc[kVgaCrtcOverflow] & 0x10u) << 4 | (_crtc[kVgaCrtcMaxScan] & 0x40u) << 3;
    const bool may_split = (h - 1u) * step > compare;

    if ((_gc[kVgaGcMode] & kVgaGcShift256) && view() == View::kChained && shift() == 2u && !may_split) {
        const uint8_t* const linear = vm.at(kWindow, kPlane);
        if (!linear) return init ? ~0ull : 0ull;
        const uint32_t w = (_crtc[kVgaCrtcColumns] + 1u) * 4u;
        const uint32_t byte_pan = static_cast<uint32_t>(_latched_preset >> 5 & 3u);
        const uint32_t x0 = (_latched_pan & 15u) / 2u;
        const uint32_t base_addr = _latched_start + byte_pan;
        for (uint32_t b = 0; b < 64u; ++b) {
            const uint32_t y0 = b * band_h;
            if (y0 >= h) break;
            const uint32_t y1 = y0 + band_h < h ? y0 + band_h : h;
            uint64_t bh = 0xCBF29CE484222325ull ^ b;
            for (uint32_t y = y0; y < y1; ++y) {
                const uint32_t off = (((base_addr + y * pitch) << 2) + x0) & 0xFFFFu;
                if (off + w <= kPlane) bh = mix_bytes(bh, linear + off, w);
                else {
                    const uint32_t part = kPlane - off;
                    bh = mix_bytes(bh, linear + off, part);
                    bh = mix_bytes(bh, linear, w - part);
                }
            }
            if (init || bh != _band_hashes[b]) {
                _band_hashes[b] = bh;
                dirty |= uint64_t{1} << b;
            }
        }
        _band_hashes_valid = true;
        return dirty;
    }

    if ((view() == View::kPlanes) && ((_gc[kVgaGcMode] & kVgaGcShift256) || (_crtc[kVgaCrtcMode] & kVgaCrtcNoCga)) &&
        shift() == 0u && !may_split) {
        if (_direct.dirty) {
            _planar_dirty_pages = ~0ull;
            _direct.dirty = 0;
        }
        const uint64_t dpages = init ? ~0ull : _planar_dirty_pages;
        _planar_dirty_pages = 0ull;
        if (!init && dpages == 0ull) return 0ull;
        const uint32_t cols = _crtc[kVgaCrtcColumns] + 1u;
        const uint32_t cmask = static_cast<uint32_t>(_cells.size()) - 1u;
        const uint32_t* const cell_data = _cells.data();
        const uint32_t byte_pan = static_cast<uint32_t>(_latched_preset >> 5 & 3u);
        const uint32_t base_addr = _latched_start + byte_pan;
        const uint32_t row_cells = cols + 1u;
        for (uint32_t b = 0; b < 64u; ++b) {
            const uint32_t y0 = b * band_h;
            if (y0 >= h) break;
            const uint32_t y1 = y0 + band_h < h ? y0 + band_h : h;
            if (!init && dpages != ~0ull) {
                const uint32_t a0 = (base_addr + y0 * pitch) & cmask;
                const uint32_t span = (y1 > y0 ? (y1 - 1u - y0) * pitch : 0u) + row_cells;
                uint64_t bmask = ~0ull;
                if (span < 65536u) {
                    const uint32_t p0 = (a0 >> 10) & 63u, p1 = ((a0 + span - 1u) >> 10) & 63u;
                    bmask = p0 <= p1 ? ((~0ull >> (63u - (p1 - p0))) << p0) : ((~0ull << p0) | (~0ull >> (63u - p1)));
                }
                if ((dpages & bmask) == 0ull) continue;
            }
            uint64_t bh = 0xCBF29CE484222325ull ^ b;
            for (uint32_t y = y0; y < y1; ++y) {
                const uint32_t idx = (base_addr + y * pitch) & cmask;
                if (idx + row_cells <= _cells.size()) {
                    bh = mix_bytes(bh, cell_data + idx, size_t{row_cells} * sizeof(uint32_t));
                } else {
                    const uint32_t part = static_cast<uint32_t>(_cells.size()) - idx;
                    bh = mix_bytes(bh, cell_data + idx, size_t{part} * sizeof(uint32_t));
                    bh = mix_bytes(bh, cell_data, size_t{row_cells - part} * sizeof(uint32_t));
                }
            }
            if (init || bh != _band_hashes[b]) {
                _band_hashes[b] = bh;
                dirty |= uint64_t{1} << b;
            }
        }
        _band_hashes_valid = true;
        return dirty;
    }

    // Fallback (CGA, split-screen, non-zero shift): fall back to whole-frame fingerprint
    const uint64_t fh = fingerprint(vm, now, reg_h);
    const bool same = !init && _last_hash != 0 && fh == _last_hash;
    _last_hash = fh;
    _band_hashes_valid = false;
    return same ? 0ull : ~0ull;
}

bool Vga::render_if_changed(Vm& vm, uint64_t now, Picture& p, bool force) const {
    if (_direct.dirty) _direct.dirty = 0, _planar_dirty_pages = ~0ull, ++_dirty_gen;
    const uint32_t gen = _dirty_gen + _vbe.dirty_gen();
    const bool buf_mismatch = _last_width == 0 || _last_height == 0 ||
                              p.width != _last_width || p.height != _last_height ||
                              p.format != _last_fmt || p.count() != size_t{_last_width} * _last_height;
    const bool pixel_buf_changed = buf_mismatch || p.data() != _last_pixels_ptr;
    const bool first_frame = buf_mismatch;
    const bool planar = !_vbe.mode() && graphics() && view() == View::kPlanes && ((_gc[kVgaGcMode] & kVgaGcShift256) || (_crtc[kVgaCrtcMode] & kVgaCrtcNoCga));
    const uint64_t reg_h = _reg_gen != _last_reg_gen ? reg_fingerprint() : _last_reg_hash;
    const bool reg_changed = _reg_gen != _last_reg_gen && reg_h != _last_reg_hash;
    _last_reg_gen = _reg_gen;

    // Planar memory only changes via tracked VGA writes: skip scanning VRAM entirely when untouched!
    if (planar && !force && !first_frame && gen == _last_gen && !reg_changed) {
        _anim_streak = 0;
        return false;
    }

    if (force || first_frame || reg_changed) {
        _vbe.invalidate_bands();
        _band_hashes_valid = false;
        _last_gen = gen, _last_reg_hash = reg_h, _last_hash = 0, _anim_streak = 0;
        _last_dirty_bands = ~0ull;
        render(vm, now, p, ~0ull);
        _last_width = p.width, _last_height = p.height, _last_fmt = p.format, _last_pixels_ptr = p.data();
        return true;
    }
    // Planar fast path during sustained animation: probe every 16th frame so partial/HUD updates recover
    if (planar && _anim_streak >= 2u && (_anim_streak & 15u) != 0u) {
        ++_anim_streak;
        _last_gen = gen, _last_reg_hash = reg_h;
        _last_dirty_bands = ~0ull;
        render(vm, now, p, ~0ull);
        _last_width = p.width, _last_height = p.height, _last_fmt = p.format, _last_pixels_ptr = p.data();
        return true;
    }
    // During sustained full-screen animation, skip VRAM hashing on 15 of every 16 frames.
    if (_anim_streak >= 2u && (_anim_streak & 15u) != 0u) {
        ++_anim_streak;
        _last_gen = gen;
        _last_dirty_bands = ~0ull;
        render(vm, now, p, ~0ull);
        _last_width = p.width, _last_height = p.height, _last_fmt = p.format, _last_pixels_ptr = p.data();
        return true;
    }

    const uint64_t bands = scan_dirty_bands(vm, now, reg_h);
    _last_gen = gen, _last_reg_hash = reg_h;
    if (bands == 0ull) {
        _anim_streak = 0;
        return false;
    }
    const int pop = __builtin_popcountll(bands);
    if (pop >= 48) {
        if (_anim_streak < 240u) ++_anim_streak;
        else _anim_streak = 2u;
        _last_dirty_bands = ~0ull;
        render(vm, now, p, ~0ull);
    } else {
        _anim_streak = 0;
        _last_dirty_bands = bands;
        // If the caller swapped/consumed p's backing buffer on the previous frame, re-render all bands into p
        // while still reporting the minimal dirty bands so the window only uploads changed bands.
        const uint64_t render_bands = pixel_buf_changed ? ~0ull : bands;
        render(vm, now, p, render_bands);
        if (_seq[kVgaSeqClock] & kVgaSeqScreenOff) _last_dirty_bands = ~0ull;
    }
    if (p.width != _last_width || p.height != _last_height || p.format != _last_fmt) _last_dirty_bands = ~0ull;
    _last_width = p.width, _last_height = p.height, _last_fmt = p.format, _last_pixels_ptr = p.data();
    return true;
}

void Vga::render(Vm& vm, uint64_t now, Picture& p, uint64_t dirty_bands) const {
    p.sx = p.sy = 1;
    if (_vbe.mode()) {
        _vbe.render(dac_rgb(), p, dirty_bands);
    } else {
        if (p.format != abi::Fmt2d::kXrgb8888) dirty_bands = ~0ull;
        p.format = abi::Fmt2d::kXrgb8888;
        if (!graphics()) render_text(vm, now, p, dirty_bands);
        else if (_gc[kVgaGcMode] & kVgaGcShift256) render_256(vm, p, dirty_bands);
        else if (_crtc[kVgaCrtcMode] & kVgaCrtcNoCga) render_16(p, dirty_bands);
        else render_cga(vm, p);
        p.sx = p.width <= 400 ? 2 : 1;
    }
    if (_seq[kVgaSeqClock] & kVgaSeqScreenOff) {
        if (p.is16()) p.pixels16.assign(p.pixels16.size(), 0);
        else p.pixels.assign(p.pixels.size(), 0);
    }
    _last_pixels_ptr = p.data();
}

} // namespace vrtl
