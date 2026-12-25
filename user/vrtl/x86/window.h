// vrtl: pictures in a window of the desktop, or without one in the middle of the display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/wm.h"
#include "common/drm2d.h"
#include "common/shm_map.h"
#include "libc/string.h"
#include "sync.h"
#include "vga.h"

#include <vector>

namespace vrtl {

class Window {
public:
    Window(abi::IoRing& ring, const char* title) : _drm(_present_ring), _page(ring), _title(title) {
        usr::ring_init(_present_ring);
    }
    ~Window() { hide(); }
    static bool possible(abi::IoRing& ring); // the host has a display

    // Queues a picture for asynchronous presentation (drops stale frames if gpu-srv is busy so CPU & audio never stall).
    bool show(Picture& p);
    void hide();
    bool shown() const { return __atomic_load_n(&_shown_flag, __ATOMIC_ACQUIRE); }
    bool failed() const { return __atomic_load_n(&_failed, __ATOMIC_ACQUIRE); }
    // What the desktop tells the window: f(const abi::WmEvent&)
    template <class F> void events(F&& f) {
        if (!__atomic_load_n(&_wm_window, __ATOMIC_ACQUIRE)) return;
        Guard guard(_session_mutex);
        const int32_t session = _wm_session;
        if (!_wm_window || session < 0) return;
        abi::WmEvent events[8];
        for (int32_t n = sizeof(events); n == sizeof(events);) {
            n = _page.read(session, 0, true, sizeof(events));
            if (n <= 0) return;
            memcpy(events, _page.data(), static_cast<size_t>(n));
            for (size_t i = 0; i < static_cast<size_t>(n) / sizeof(events[0]); ++i) f(events[i]);
        }
    }

private:
    bool open(uint32_t width, uint32_t height, uint32_t surf_w, uint32_t surf_h);
    void close_drm();
    void fit(Picture& p, uint32_t& out_w, uint32_t& out_h) const;
    void connect(); // to the desktop, if there is one
    bool fail();
    bool draw(const Picture& p);
    bool present_one(Picture& p);
    void present_loop();
    int32_t request(abi::WmOp op, int32_t pass_fd = -1);

    abi::IoRing _present_ring{};
    usr::Drm2d _drm;
    usr::SharedPage _page; // for events
    const char* _title;
    Mutex _mutex{}, _session_mutex{};
    Event _wake{};
    Thread _thread{};
    Picture _pending{};
    bool _failed = false, _fresh = false, _gpu_scale = false;
    bool _shown_flag = false, _has_pending = false, _quit = false, _started = false;
    int32_t _session = -1, _wm_session = -1;
    uint32_t _window = 0, _wm_window = 0, _surface = 0, _width = 0, _height = 0, _surf_w = 0, _surf_h = 0;
    uint32_t _last_sx = 0, _last_sy = 0;
    std::vector<uint32_t> _shown{}, _scaled{};
};

} // namespace vrtl
