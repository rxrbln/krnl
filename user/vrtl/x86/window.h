// vrtl: pictures in a window of the desktop, or without one in the middle of the display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/wm.h"
#include "common/drm2d.h"
#include "common/shm_map.h"
#include "libc/string.h"
#include "vga.h"

#include <vector>

namespace vrtl {

class Window {
public:
    Window(abi::IoRing& ring, const char* title) : _ring(ring), _drm(ring), _page(ring), _title(title) {}
    ~Window() { hide(); }
    static bool possible(abi::IoRing& ring); // the host has a display

    // Shows a picture, of which it draws the rows that differ from the last one. Without a desktop a small one is enlarged
    // (sx, sy). False: it cannot, and never will.
    bool show(Picture& p);
    void hide();
    bool shown() const { return _surface != 0; }
    bool failed() const { return _failed; }
    // What the desktop tells the window: f(const abi::WmEvent&)
    template <class F> void events(F&& f) {
        if (!_window) return;
        abi::WmEvent events[8];
        for (int32_t n = sizeof(events); n == sizeof(events);) {
            n = _page.read(_session, 0, true, sizeof(events));
            if (n <= 0) return;
            memcpy(events, _page.data(), static_cast<size_t>(n));
            for (size_t i = 0; i < static_cast<size_t>(n) / sizeof(events[0]); ++i) f(events[i]);
        }
    }

private:
    bool open(uint32_t width, uint32_t height, uint32_t surf_w, uint32_t surf_h);
    void fit(Picture& p, uint32_t& out_w, uint32_t& out_h) const;
    void connect(); // to the desktop, if there is one
    bool fail();
    bool draw(const Picture& p);
    int32_t request(abi::WmOp op, int32_t pass_fd = -1);

    abi::IoRing& _ring;
    usr::Drm2d _drm;
    usr::SharedPage _page; // for events
    const char* _title;
    bool _failed = false, _fresh = false, _gpu_scale = false;
    int32_t _session = -1;
    uint32_t _window = 0, _surface = 0, _width = 0, _height = 0, _surf_w = 0, _surf_h = 0;
    std::vector<uint32_t> _shown{}, _scaled{};
};

} // namespace vrtl
