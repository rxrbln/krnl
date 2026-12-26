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

// The picture, with the pointer of the mouse driver over it where a program shows that
bool VgaScreen::show(Machine& machine, uint64_t now, bool changed) {
    constexpr uint32_t kRows = 12;
    constexpr uint16_t kShape[kRows] = {0x800, 0xC00, 0xE00, 0xF00, 0xF80, 0xFC0, 0xFE0, 0xFF0, 0xF80, 0xD80, 0x8C0, 0x0C0}; // an arrow
    int32_t at[2] = {-1, -1};
    Mouse* const mouse = machine.firmware()->mouse();
    if (!mouse || !mouse->pointer(machine, _picture.width, _picture.height, at[0], at[1])) at[0] = at[1] = -1;
    if (!changed && at[0] == _pointer[0] && at[1] == _pointer[1]) return true;
    _pointer[0] = at[0], _pointer[1] = at[1];
    if (at[0] < 0) {
        if (_consumed) machine.vga().render(machine.vm(), now, _picture);
        _consumed = true;
        return _window.show(_picture, true);
    }
    if (_consumed) machine.vga().render(machine.vm(), now, _picture), _consumed = false;
    _with_pointer = _picture;
    for (uint32_t row = 0; row < kRows; ++row)
        for (uint32_t column = 0; column < kRows; ++column) {
            const uint32_t x = static_cast<uint32_t>(at[0]) + column, y = static_cast<uint32_t>(at[1]) + row;
            if (x >= _picture.width || y >= _picture.height || !(kShape[row] << column & 0x800u)) continue;
            const bool edge = column == 0 || !(kShape[row] << (column - 1u) & 0x800u) || !(kShape[row] << (column + 1u) & 0x800u) || row + 1u == kRows || !(kShape[row + 1u] << column & 0x800u);
            _with_pointer.pixels[size_t{y} * _picture.width + x] = edge ? 0x000000u : 0xFFFFFFu;
        }
    const bool ok = _window.show(_with_pointer, true);
    _picture.sx = _with_pointer.sx, _picture.sy = _with_pointer.sy; // as the window has enlarged it
    return ok;
}

void Screens::frame(Machine& machine, uint64_t now) {
    if (!_screens[0] || !_screens[0]->shows(machine.vga())) return _screens[1]->frame(machine, now);
    _screens[1]->hide();
    _screens[0]->frame(machine, now);
}

} // namespace vrtl
