// vrtl: the screen of a VGA in a window
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vga_screen.h"

#include "machine.h"
#include "mouse.h"

namespace vrtl {

// Key codes up to 88 are those of scan code set 1; the others have a prefix there.
void VgaScreen::keys(Machine& machine) {
    constexpr struct { uint8_t code, scan; } kExtended[] = {{96, 0x1C}, {97, 0x1D}, {98, 0x35}, {100, 0x38}, {102, 0x47}, {103, 0x48}, {104, 0x49}, {105, 0x4B},
                                                            {106, 0x4D}, {107, 0x4F}, {108, 0x50}, {109, 0x51}, {110, 0x52}, {111, 0x53}};
    constexpr uint8_t kPrefix = 0xE0, kRelease = 0x80, kPlainKeys = 88;
    _window.events([&](const abi::WmEvent& e) {
        if (e.type == static_cast<uint16_t>(abi::WmEvType::kClose)) machine.stop(Machine::Stop::kQuit);
        Mouse* const mouse = machine.firmware()->mouse();
        const bool moved = e.type == static_cast<uint16_t>(abi::WmEvType::kPointerMove), button = e.type == static_cast<uint16_t>(abi::WmEvType::kPointerBtn);
        if (button && e.a >= 0 && e.a < static_cast<int32_t>(Mouse::kButtons)) _buttons = e.b ? _buttons | 1u << e.a : _buttons & ~(1u << e.a);
        // The window has the picture with each pixel sx by sy large.
        if (mouse && (moved || button) && _picture.sx && _picture.sy)
            mouse->moved(machine, (moved ? e.a : e.c) / static_cast<int32_t>(_picture.sx), (moved ? e.b : e.d) / static_cast<int32_t>(_picture.sy), _picture.width, _picture.height, _buttons);
        if (e.type != static_cast<uint16_t>(abi::WmEvType::kKey)) return;
        const uint8_t up = e.b ? 0 : kRelease;
        if (e.a > 0 && e.a <= kPlainKeys) machine.ps2().key(static_cast<uint8_t>(e.a | up));
        for (const auto& k : kExtended)
            if (e.a == k.code) machine.ps2().key(kPrefix), machine.ps2().key(k.scan | up);
    });
}

void VgaScreen::frame(Machine& machine, uint64_t now) {
    if (!shows(machine.vga())) return hide();
    const bool changed = machine.vga().render_if_changed(machine.vm(), now, _picture, !_window.shown());
    if (changed) _consumed = false;
    if (!show(machine, now, changed)) return;
    keys(machine);
}

void VgaScreen::save_patch(int32_t x0, int32_t y0, uint32_t w, uint32_t h) {
    const int32_t rx0 = x0 < 0 ? 0 : x0;
    const int32_t ry0 = y0 < 0 ? 0 : y0;
    const int32_t rx1 = x0 + static_cast<int32_t>(w) > static_cast<int32_t>(_picture.width) ? static_cast<int32_t>(_picture.width) : x0 + static_cast<int32_t>(w);
    const int32_t ry1 = y0 + static_cast<int32_t>(h) > static_cast<int32_t>(_picture.height) ? static_cast<int32_t>(_picture.height) : y0 + static_cast<int32_t>(h);
    if (rx0 >= rx1 || ry0 >= ry1) {
        _has_patch = false;
        return;
    }
    _patch_x = static_cast<uint32_t>(rx0), _patch_y = static_cast<uint32_t>(ry0);
    _patch_w = static_cast<uint32_t>(rx1 - rx0), _patch_h = static_cast<uint32_t>(ry1 - ry0);
    for (uint32_t r = 0; r < _patch_h; ++r)
        memcpy(&_saved_patch[size_t{r} * _patch_w], &_picture.pixels[size_t{_patch_y + r} * _picture.width + _patch_x], size_t{_patch_w} * sizeof(uint32_t));
    _has_patch = true;
}

void VgaScreen::restore_patch() {
    if (!_has_patch) return;
    if (_patch_y + _patch_h <= _picture.height && _patch_x + _patch_w <= _picture.width &&
        _picture.pixels.size() == size_t{_picture.width} * _picture.height) {
        for (uint32_t r = 0; r < _patch_h; ++r)
            memcpy(&_picture.pixels[size_t{_patch_y + r} * _picture.width + _patch_x], &_saved_patch[size_t{r} * _patch_w], size_t{_patch_w} * sizeof(uint32_t));
    }
    _has_patch = false;
}

// The picture, with the pointer of the mouse driver over it where a program shows that
bool VgaScreen::show(Machine& machine, uint64_t now, bool changed) {
    constexpr uint32_t kRows = 12;
    constexpr uint16_t kShape[kRows] = {0x800, 0xC00, 0xE00, 0xF00, 0xF80, 0xFC0, 0xFE0, 0xFF0, 0xF80, 0xD80, 0x8C0, 0x0C0}; // an arrow
    int32_t at[2] = {-1, -1};
    Mouse* const mouse = machine.firmware()->mouse();
    if (!mouse || !mouse->pointer(machine, _picture.width, _picture.height, at[0], at[1])) at[0] = at[1] = -1;
    if (!changed && at[0] == _pointer[0] && at[1] == _pointer[1]) return true;
    _pointer[0] = at[0], _pointer[1] = at[1];

    uint32_t dirty_y0 = _picture.height, dirty_y1 = 0;
    bool cursor_only = false;
    if (changed) {
        // Freshly rendered full framebuffer: previous patch is obsolete.
        _has_patch = false;
    } else if (!_consumed && _picture.pixels.size() == size_t{_picture.width} * _picture.height) {
        // Cursor-only move (or hide) on an unchanged screen: restore old 16x16 patch instead of re-rendering VGA/VBE.
        cursor_only = true;
        if (_has_patch) {
            if (_patch_y < dirty_y0) dirty_y0 = _patch_y;
            if (_patch_y + _patch_h > dirty_y1) dirty_y1 = _patch_y + _patch_h;
            restore_patch();
        }
    } else {
        // Buffer was previously consumed without a cursor; render once so subsequent cursor moves can patch in place.
        machine.vga().render(machine.vm(), now, _picture);
        _consumed = false;
        _has_patch = false;
    }

    if (at[0] >= 0) {
        int16_t hot_x = 0, hot_y = 0;
        uint16_t smask[16]{}, cmask[16]{};
        if (mouse && mouse->custom_cursor(hot_x, hot_y, smask, cmask)) {
            save_patch(at[0] - hot_x, at[1] - hot_y, 16u, 16u);
            for (uint32_t row = 0; row < 16u; ++row)
                for (uint32_t col = 0; col < 16u; ++col) {
                    const int32_t px = at[0] - hot_x + static_cast<int32_t>(col), py = at[1] - hot_y + static_cast<int32_t>(row);
                    if (px < 0 || py < 0 || static_cast<uint32_t>(px) >= _picture.width || static_cast<uint32_t>(py) >= _picture.height) continue;
                    const bool sbit = (smask[row] >> (15u - col)) & 1u, cbit = (cmask[row] >> (15u - col)) & 1u;
                    uint32_t& dst = _picture.pixels[static_cast<size_t>(py) * _picture.width + static_cast<uint32_t>(px)];
                    if (!sbit && !cbit) dst = 0x000000u;
                    else if (!sbit && cbit) dst = 0xFFFFFFu;
                    else if (sbit && cbit) dst ^= 0xFFFFFFu;
                }
        } else {
            save_patch(at[0], at[1], kRows, kRows);
            for (uint32_t row = 0; row < kRows; ++row)
                for (uint32_t column = 0; column < kRows; ++column) {
                    const int32_t px = at[0] + static_cast<int32_t>(column), py = at[1] + static_cast<int32_t>(row);
                    if (px < 0 || py < 0 || static_cast<uint32_t>(px) >= _picture.width || static_cast<uint32_t>(py) >= _picture.height || !(kShape[row] << column & 0x800u)) continue;
                    const bool edge = column == 0 || !(kShape[row] << (column - 1u) & 0x800u) || !(kShape[row] << (column + 1u) & 0x800u) || row + 1u == kRows || !(kShape[row + 1u] << column & 0x800u);
                    _picture.pixels[static_cast<size_t>(py) * _picture.width + static_cast<uint32_t>(px)] = edge ? 0x000000u : 0xFFFFFFu;
                }
        }
        if (_has_patch) {
            if (_patch_y < dirty_y0) dirty_y0 = _patch_y;
            if (_patch_y + _patch_h > dirty_y1) dirty_y1 = _patch_y + _patch_h;
        }
    }
    if (cursor_only) {
        if (dirty_y0 >= dirty_y1) return true;
        return _window.show(_picture, false, dirty_y0, dirty_y1);
    }
    if (at[0] >= 0) {
        // Keep _picture intact so future cursor-only moves can patch without re-rendering.
        _consumed = false;
        return _window.show(_picture, false);
    }
    _consumed = true;
    return _window.show(_picture, true);
}

void Screens::frame(Machine& machine, uint64_t now) {
    if (!_screens[0] || !_screens[0]->shows(machine.vga())) return _screens[1]->frame(machine, now);
    _screens[1]->hide();
    _screens[0]->frame(machine, now);
}

} // namespace vrtl
