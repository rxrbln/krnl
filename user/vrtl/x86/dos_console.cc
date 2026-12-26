// vrtl: DOS: characters and lines of the console
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "dos.h"
#include "dos_data.h"

namespace vrtl {

void Dos::echo(uint8_t c) {
    if (c < ' ' && c != '\r' && c != '\n' && c != '\b' && c != '\t') put_char('^'), c = static_cast<uint8_t>(c + '@');
    put_char(c);
}

bool Dos::read_char(uint8_t& c) {
    if (!_console.is_terminal()) { // a file or pipe instead of the keyboard
        const int typed = _console.read(-1);
        if (typed < 0) return end(0, 0), false;
        c = typed == '\n' ? '\r' : static_cast<uint8_t>(typed);
        return true;
    }
    if (_input_at < _input.size()) { // the second byte of a key without a character
        c = static_cast<uint8_t>(_input[_input_at++]);
        if (_input_at == _input.size()) {
            _input.clear(), _input_at = 0;
            _vm.put(linear(kDosData, kFastKeySlow), static_cast<uint8_t>(0u));
        }
        return true;
    }
    uint16_t code = 0;
    if (!key(true, code)) return again(), false;
    c = static_cast<uint8_t>(code);
    if (!c) {
        _input = static_cast<char>(code >> 8), _input_at = 0;
        _vm.put(linear(kDosData, kFastKeySlow), static_cast<uint8_t>(1u));
    }
    if (c == 3 && ah() != 0x07 && ah() != 0x06) {
        echo(c), put_char('\r'), put_char('\n');
        return end(0, 1), false;
    }
    return true;
}

// INT 21h, AH=0Ah
void Dos::read_line() {
    const uint32_t at = linear(_g->ds.selector, _g->rdx), max = _vm.get<uint8_t>(at);
    for (uint8_t c; read_char(c);) {
        if (c == '\r') {
            _vm.put(at + 1u, static_cast<uint8_t>(_line.size()));
            _line += '\r';
            for (size_t i = 0; i < _line.size() && i < max; ++i) _vm.put(at + 2u + i, _line[i]);
            _line.clear();
            return put_char('\r');
        }
        if (c == '\b') {
            if (!_line.empty()) _line.pop_back(), put_char('\b'), put_char(' '), put_char('\b');
        } else if (!c) {
            read_char(c); // no editing keys
        } else if (_line.size() + 1u < max) {
            _line += static_cast<char>(c);
            echo(c);
        } else {
            put_char(7);
        }
    }
}

} // namespace vrtl
