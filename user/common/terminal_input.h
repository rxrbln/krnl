// Terminal key translation for USB, PS/2 and VirtIO keyboards
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/input.h"

namespace usr {

inline char terminal_ascii(const abi::InputEvent& key) {
    const uint8_t ch = key.ascii, lower = ch | 32u;
    return static_cast<char>((key.mods & abi::kModCtrl) && lower >= 'a' && lower <= 'z' ? ch & 31u : ch);
}

// USB uses Set 1 keypad codes for navigation. VirtIO also reports Linux keycodes.
inline const char* terminal_key_sequence(uint16_t code) {
    switch (code) {
    case 0x48: case 103: return "\x1b[A";  // Up
    case 0x50: case 108: return "\x1b[B";  // Down
    case 0x4d: case 106: return "\x1b[C";  // Right
    case 0x4b: case 105: return "\x1b[D";  // Left
    case 0x47: case 102: return "\x1b[H";  // Home
    case 0x4f: case 107: return "\x1b[F";  // End
    case 0x53: case 111: return "\x1b[3~"; // Delete
    default: return nullptr;
    }
}

inline const char* terminal_key_sequence(const abi::InputEvent& key) {
    if (key.ascii == '\t' && (key.mods & abi::kModShift)) return "\x1b[Z";
    return key.ascii ? nullptr : terminal_key_sequence(key.code);
}

} // namespace usr
