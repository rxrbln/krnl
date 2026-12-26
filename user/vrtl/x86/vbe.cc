// vrtl: the modes of VBE and their linear memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vbe.h"

#include "libc/string.h"
#include "vga.h"

#include <iterator>

namespace vrtl {

// Up to 11Bh those of the standard, behind them what else cards have
static constexpr VbeMode kModes[] = {
    {0x100, 640, 400, 8},     {0x101, 640, 480, 8},    {0x102, 800, 600, 4},    {0x103, 800, 600, 8},    {0x104, 1024, 768, 4},   {0x105, 1024, 768, 8},   {0x106, 1280, 1024, 4},
    {0x107, 1280, 1024, 8},   {0x108, 80, 60, 0},      {0x109, 132, 25, 0},     {0x10A, 132, 43, 0},     {0x10B, 132, 50, 0},     {0x10C, 132, 60, 0},     {0x10D, 320, 200, 15},
    {0x10E, 320, 200, 16},    {0x10F, 320, 200, 24},   {0x110, 640, 480, 15},   {0x111, 640, 480, 16},   {0x112, 640, 480, 24},   {0x113, 800, 600, 15},   {0x114, 800, 600, 16},
    {0x115, 800, 600, 24},    {0x116, 1024, 768, 15},  {0x117, 1024, 768, 16},  {0x118, 1024, 768, 24},  {0x119, 1280, 1024, 15}, {0x11A, 1280, 1024, 16}, {0x11B, 1280, 1024, 24},
    {0x140, 320, 200, 32},    {0x141, 640, 400, 32},   {0x142, 640, 480, 32},   {0x143, 800, 600, 32},   {0x144, 1024, 768, 32},  {0x145, 1280, 1024, 32}, {0x146, 320, 200, 8},
    {0x147, 320, 240, 8},     {0x148, 400, 300, 8},    {0x149, 512, 384, 8},    {0x14A, 320, 240, 16},   {0x14B, 400, 300, 16},   {0x14C, 512, 384, 16},   {0x14D, 640, 400, 16},
    {0x14E, 320, 240, 32},    {0x14F, 400, 300, 32},   {0x150, 512, 384, 32},
};

const VbeMode* Vbe::modes(uint32_t& count) { return count = std::size(kModes), kModes; }

const VbeMode* Vbe::find(uint32_t number) {
    for (const VbeMode& m : kModes)
        if (m.number == number) return &m;
    return nullptr;
}

bool Vbe::open(Vm& vm) {
    constexpr uint32_t kMost = 8u << 20, kLeast = 1u << 20;
    constexpr uint64_t kTop = 0xF0000000;
    for (uint32_t n = kMost; !_memory.host && n >= kLeast; n /= 2)
        if (vm.create_memory(n, _memory)) {
            const uint64_t top = vm.caps().max_gpa < kTop ? vm.caps().max_gpa : kTop, at = (top - n) & ~uint64_t{kMost - 1u};
            if (top > n && at >= vm.ram_size() && vm.show(at, n, _memory, 0)) _address = at;
        }
    return _memory.host != nullptr;
}

bool Vbe::set_pitch(uint32_t bytes) {
    if (!_mode || bytes < _mode->width * _mode->bytes() || uint64_t{bytes} * _mode->height > this->bytes()) return false;
    _pitch = bytes;
    ++_dirty_gen;
    if (!set_start(_start)) _start = 0;
    return true;
}

bool Vbe::set_start(uint32_t offset) {
    if (!_mode || uint64_t{offset} + uint64_t{_pitch} * (_mode->height - 1u) + _mode->width * _mode->bytes() > bytes()) return false;
    _start = offset;
    ++_dirty_gen;
    return true;
}

uint8_t* Vbe::pixel_at(uint32_t x, uint32_t y) const { return _mode && x < _mode->width && y < _mode->height ? at(_start + y * _pitch + x * _mode->bytes(), _mode->bytes()) : nullptr; }

uint32_t Vbe::pixel(uint32_t x, uint32_t y) const {
    uint32_t v = 0;
    if (const uint8_t* p = pixel_at(x, y)) memcpy(&v, p, _mode->bytes());
    return v;
}

void Vbe::set_pixel(uint32_t x, uint32_t y, uint32_t v) {
    if (uint8_t* p = pixel_at(x, y)) memcpy(p, &v, _mode->bytes()), ++_dirty_gen;
}

void Vbe::render(const uint32_t (&colors)[256], Picture& p) const {
    if (!_mode || !_memory.host) return;
    const uint32_t w = p.width = _mode->width;
    p.height = _mode->height;
    p.sx = p.sy = w <= 512 ? 2 : 1;
    p.pixels.resize(size_t{w} * p.height);
    const uint8_t bits = _mode->bits;
    if ((bits == 15 || bits == 16) && _lut_bits != bits) {
        _lut16.resize(65536u);
        const uint32_t green = bits == 15 ? 5u : 6u, gmask = (1u << green) - 1u;
        auto wide = [](uint32_t v, uint32_t b) { return (v << (8u - b) | v >> (2u * b - 8u)) & 0xFFu; };
        for (uint32_t v = 0; v < 65536u; ++v)
            _lut16[v] = wide((v >> (5u + green)) & 31u, 5u) << 16 | wide((v >> 5u) & gmask, green) << 8 | wide(v & 31u, 5u);
        _lut_bits = bits;
    }
    uint32_t* to = p.pixels.data();
    for (uint32_t y = 0; y < p.height; ++y, to += w) {
        const uint8_t* from = _memory.host + _start + y * _pitch;
        switch (bits) {
        case 8: {
            uint32_t x = 0;
            for (; x + 4u <= w; x += 4u) {
                to[x] = colors[from[x]];
                to[x + 1u] = colors[from[x + 1u]];
                to[x + 2u] = colors[from[x + 2u]];
                to[x + 3u] = colors[from[x + 3u]];
            }
            for (; x < w; ++x) to[x] = colors[from[x]];
            break;
        }
        case 15:
        case 16: {
            const uint32_t* const lut = _lut16.data();
            uint32_t x = 0;
            for (; x + 4u <= w; x += 4u) {
                uint64_t q;
                memcpy(&q, from + x * 2u, 8);
                to[x] = lut[q & 0xFFFFu];
                to[x + 1u] = lut[(q >> 16) & 0xFFFFu];
                to[x + 2u] = lut[(q >> 32) & 0xFFFFu];
                to[x + 3u] = lut[q >> 48];
            }
            for (; x < w; ++x) {
                uint16_t v;
                memcpy(&v, from + x * 2u, 2);
                to[x] = lut[v];
            }
            break;
        }
        case 24: {
            uint32_t x = 0;
            for (; x + 1u < w; ++x, from += 3) {
                uint32_t v;
                memcpy(&v, from, 4);
                to[x] = v & 0xFFFFFFu;
            }
            if (x < w) to[x] = static_cast<uint32_t>(from[2]) << 16 | static_cast<uint32_t>(from[1]) << 8 | from[0];
            break;
        }
        default: {
            uint32_t x = 0;
            for (; x + 4u <= w; x += 4u) {
                uint32_t v[4];
                memcpy(v, from + x * 4u, 16);
                to[x] = v[0] & 0xFFFFFFu, to[x + 1u] = v[1] & 0xFFFFFFu;
                to[x + 2u] = v[2] & 0xFFFFFFu, to[x + 3u] = v[3] & 0xFFFFFFu;
            }
            for (; x < w; ++x) {
                uint32_t v;
                memcpy(&v, from + x * 4u, 4);
                to[x] = v & 0xFFFFFFu;
            }
        }
        }
    }
}

} // namespace vrtl
