// vrtl: the screen of the VGA's text modes on the terminal
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "console.h"
#include "screen.h"

namespace vrtl {

// Characters as UTF-8 in the 16 colors of the terminal: a palette that a program has changed does not show.
class TermScreen : public Screen {
public:
    explicit TermScreen(Console& console, bool auto_text = false) : _console(console), _auto_text(auto_text) {}
    ~TermScreen() override;

    bool shows(const Vga& vga) const override { return !vga.graphics() && (!_auto_text || vga.text_active()); }
    void frame(Machine& machine, uint64_t now) override;

private:
    void put(const char* text);
    void put_number(uint32_t n);
    void move(uint32_t row, uint32_t column);
    void set_colors(uint8_t attribute, bool blinks);

    static constexpr uint32_t kNone = ~0u;
    Console& _console;
    Vga::Text _text{};
    std::vector<uint16_t> _shown{};
    uint32_t _columns = 0, _rows = 0, _row = kNone, _column = kNone; // the last two: where the terminal writes next
    uint32_t _attribute = kNone, _cursor = kNone;
    bool _used = false, _auto_text = false;
};

} // namespace vrtl
