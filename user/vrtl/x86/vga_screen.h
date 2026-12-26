// vrtl: the screen of a VGA in a window
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "screen.h"
#include "window.h"

namespace vrtl {

class VgaScreen : public Screen {
public:
    // With text all text modes are shown; with auto_text full-screen TUI/menus show automatically.
    VgaScreen(abi::IoRing& ring, const char* title, bool text, bool auto_text = false)
        : _window(ring, title), _text(text), _auto_text(auto_text) {}

    bool shows(const Vga& vga) const override {
        return !_window.failed() && (_text || vga.graphics() || (_auto_text && vga.text_active()));
    }
    void frame(Machine& machine, uint64_t now) override;
    void hide() override {
        if (_window.shown()) _window.hide();
    }

private:
    void keys(Machine& machine);
    bool show(Machine& machine, uint64_t now, bool changed);

    Window _window;
    bool _text, _auto_text, _consumed = false;
    Picture _picture{}, _with_pointer{};
    int32_t _pointer[2] = {-1, -1}; // where it is drawn
    uint32_t _buttons = 0;
};

} // namespace vrtl
