// Terminal sequences of the boot console's screens: cursor addressing, clearing, colors
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "boot_text.h"

namespace hal {

// Screen has columns(), rows(), draw(row, column, code, attribute), erase(row, from, to) and advance(), which makes
// room below the last row and returns the row to go on in. Attributes are those of VGA text.
template <class Screen> struct AnsiText {
    static constexpr uint8_t kPlain = 0x07;

    uint32_t row = 0, col = 0;
    uint8_t attribute = kPlain;
    bool cursor_visible = true;

    void feed(char c) {
        if (c == '\x1b') {
            state = state == State::kString ? State::kStringEnd : State::kEscape;
            text.columns = {};
            return;
        }
        switch (state) {
        case State::kText: break;
        case State::kEscape: return escape(c);
        case State::kStringEnd: state = State::kText; return;
        case State::kString:
            if (c == '\a') state = State::kText;
            return;
        case State::kSequence:
            if (static_cast<uint8_t>(c) >= ' ') return sequence(c);
            state = State::kText; // broken off by a control character
        }
        switch (c) {
        case '\r': move(row, 0); break;
        case '\n': next_row(); break;
        case '\b': move(row, col - (col != 0)); break;
        case '\t': move(row, (col | 7u) + 1u); break;
        default: text_cells(text, c, [&](uint8_t code) { cell(code); });
        }
    }

private:
    enum class State : uint8_t { kText, kEscape, kSequence, kString, kStringEnd };
    static constexpr uint32_t kParameters = 16; // more are ignored, as VT terminals do

    State state = State::kText;
    bool full = false; // the row is: the next character goes to the next one
    char prefix = 0;
    uint32_t parameter[kParameters]{}, count = 0;
    uint32_t saved_row = 0, saved_col = 0;
    uint8_t color = kPlain;
    bool bold = false, reverse = false;
    BootText text;

    Screen& screen() { return static_cast<Screen&>(*this); }

    void move(uint32_t to_row, uint32_t to_col) {
        const uint32_t rows = screen().rows(), columns = screen().columns();
        row = to_row < rows ? to_row : rows - 1u;
        col = to_col < columns ? to_col : columns - 1u;
        full = false;
    }

    void next_row() {
        move(row, 0);
        row = row + 1u < screen().rows() ? row + 1u : screen().advance();
    }

    void cell(uint8_t code) {
        if (full) next_row();
        screen().draw(row, col, code, attribute);
        if (col + 1u < screen().columns()) ++col;
        else full = true;
    }

    void escape(char c) {
        if (c >= ' ' && c <= '/') return; // character sets
        state = State::kText;
        switch (c) {
        case '[':
            state = State::kSequence;
            prefix = 0, count = 0, parameter[0] = 0;
            break;
        case ']': case 'P': case '_': case '^': state = State::kString; break;
        case '7': saved_row = row, saved_col = col; break;
        case '8': move(saved_row, saved_col); break;
        case 'c':
            cursor_visible = true;
            colors(0), attribute = kPlain;
            clear(0, screen().rows());
            move(0, 0);
        }
    }

    void sequence(char c) {
        if (c >= '0' && c <= '9') {
            if (count < kParameters && parameter[count] < 10000u) parameter[count] = parameter[count] * 10u + static_cast<uint32_t>(c - '0');
        } else if (c == ';' || c == ':') {
            if (count < kParameters && ++count < kParameters) parameter[count] = 0;
        } else if (c < '@') {
            prefix = c;
        } else {
            state = State::kText;
            if (count < kParameters) ++count;
            if (prefix == 0) command(c);
            else if (prefix == '?' && parameter[0] == 25u && (c == 'h' || c == 'l')) cursor_visible = c == 'h';
        }
    }

    void command(char c) {
        const uint32_t first = parameter[0], n = first ? first : 1u;
        const uint32_t rows = screen().rows(), columns = screen().columns();
        const uint32_t up = row > n ? row - n : 0u;
        switch (c) {
        case 'A': move(up, col); break;
        case 'B': move(row + n, col); break;
        case 'C': move(row, col + n); break;
        case 'D': move(row, col > n ? col - n : 0u); break;
        case 'E': move(row + n, 0); break;
        case 'F': move(up, 0); break;
        case 'G': case '`': move(row, n - 1u); break;
        case 'd': move(n - 1u, col); break;
        case 'H': case 'f': move(n - 1u, count > 1u && parameter[1] ? parameter[1] - 1u : 0u); break;
        case 'J':
            if (first == 0) screen().erase(row, col, columns), clear(row + 1u, rows);
            else if (first == 1) clear(0, row), screen().erase(row, 0, col + 1u);
            else if (first == 2) clear(0, rows);
            break;
        case 'K':
            if (first <= 2) screen().erase(row, first == 0 ? col : 0u, first == 1 ? col + 1u : columns);
            break;
        case 'm':
            for (uint32_t i = 0; i < count; ++i) {
                // 256 and direct colors, which the screen does not have
                if (parameter[i] == 38 || parameter[i] == 48) i += i + 1u < count && parameter[i + 1u] == 5 ? 2u : 4u;
                else colors(parameter[i]);
            }
            attribute = static_cast<uint8_t>((reverse ? (color & 7u) << 4 | color >> 4 : color) | (bold ? 8u : 0u));
        }
    }

    void clear(uint32_t from, uint32_t to) {
        for (; from < to; ++from) screen().erase(from, 0, screen().columns());
    }

    void colors(uint32_t n) {
        const auto vga = [](uint32_t ansi) { return (ansi & 2u) | (ansi & 1u) << 2 | ansi >> 2; };
        if (n == 0) color = kPlain, bold = reverse = false;
        else if (n == 1) bold = true;
        else if (n == 22) bold = false;
        else if (n == 7 || n == 27) reverse = n == 7;
        else if (n >= 30 && n <= 37) color = static_cast<uint8_t>((color & 0x70u) | vga(n - 30u));
        else if (n >= 40 && n <= 47) color = static_cast<uint8_t>((color & 7u) | vga(n - 40u) << 4);
        else if (n == 39) color = static_cast<uint8_t>((color & 0x70u) | 7u);
        else if (n == 49) color &= 7u;
    }
};

} // namespace hal
