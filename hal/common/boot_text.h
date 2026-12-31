// UTF-8 text on the screens of the boot console, whose fonts have code page 437
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/cp437.h"
#include "abi/utf8.h"

namespace hal {

struct BootText {
    utf8::Decoder decoder;
    utf8::Columns columns;
};

// Calls cell(code) for each column that a byte adds; "?" stands for what the font does not have.
template <class Cell> void text_cells(BootText& text, char byte, Cell&& cell) {
    text.decoder.feed(byte, [&](uint32_t c) {
        if (utf8::is_control(c)) return;
        const uint32_t n = text.columns.feed(c);
        const bool joined = text.columns.joined();
        const uint8_t code = c == utf8::kInvalid ? 0u : cp437::encode(c);
        for (uint32_t i = 0; i < n; ++i) cell(i != 0 || joined ? static_cast<uint8_t>(' ') : code != 0 ? code : static_cast<uint8_t>('?'));
    });
}

} // namespace hal
