// vrtl: pictures in a window of the desktop, or without one in the middle of the display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "window.h"

#include "libc/stdio.h"
#include "libc/string.h"

namespace vrtl {

constexpr abi::Fmt2d kFormat = abi::Fmt2d::kXrgb8888;

bool Window::possible(abi::IoRing& ring) {
    usr::Drm2d drm(ring);
    return drm.open();
}

int32_t Window::request(abi::WmOp op, int32_t pass_fd) {
    abi::WmReq q{};
    q.op = static_cast<uint32_t>(op), q.win_id = _window;
    q.width = _width, q.height = _height, q.flags = abi::kWmFlagOpaque;
    for (size_t i = 0; i + 1u < sizeof(q.title) && _title[i]; ++i) q.title[i] = _title[i];
    abi::Sqe s = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(_session), reinterpret_cast<uintptr_t>(&q), sizeof(q), 0, 1);
    s.flags = abi::kSqeFlagWaitReply;
    if (pass_fd >= 0) s.flags |= abi::kSqeFlagPassFd, s.aux[2] = static_cast<uint32_t>(pass_fd);
    int32_t r;
    do r = usr::ring_call(_present_ring, s);
    while (r == abi::kErrAgain);
    return r;
}

void Window::connect() {
    if (_session >= 0) return;
    int32_t sess = -1;
    do sess = usr::p9_open(_present_ring, "/wm/session", abi::kOpenRead | abi::kOpenWrite);
    while (sess == abi::kErrAgain);
    Guard guard(_session_mutex);
    _session = sess;
    _wm_session = sess;
}

bool Window::open(uint32_t width, uint32_t height, uint32_t surf_w, uint32_t surf_h) {
    auto close_fd = [this](int32_t fd) { usr::ring_call(_present_ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 1)); };
    close_drm();
    connect();
    _width = width, _height = height;
    // Without a desktop, let gpu-srv scale directly from the unscaled VGA surface (4x-9x less SHM upload traffic!).
    _gpu_scale = _session < 0 && (_drm.caps & abi::kDrmCapComposite) != 0 && (surf_w != width || surf_h != height);
    _surf_w = _gpu_scale ? surf_w : width;
    _surf_h = _gpu_scale ? surf_h : height;
    if (!(_surface = _drm.create(kFormat, _surf_w, _surf_h))) return false;
    _fresh = true;
    if (_session < 0) { // no desktop
        _drm.begin(abi::GpuCmdOp::kFillRect);
        _drm.put(abi::kDrmHandleScanout, 0u, 0u, _drm.width, _drm.height, 0u);
        _drm.end();
        const bool ok = _drm.submit() == 0;
        if (ok) __atomic_store_n(&_bare_console, true, __ATOMIC_RELEASE);
        return ok;
    }
    const int32_t id = request(abi::WmOp::kCreateWindow), buffer = _drm.export_bo(_surface);
    if (id > 0) _window = static_cast<uint32_t>(id);
    const bool ok = id > 0 && buffer >= 0 && request(abi::WmOp::kAttachBuffer, buffer) == 0;
    if (buffer >= 0) close_fd(buffer);
    if (ok) {
        Guard guard(_session_mutex);
        _wm_session = _session;
        __atomic_store_n(&_wm_window, _window, __ATOMIC_RELEASE);
    }
    return ok;
}

void Window::close_drm() {
    {
        Guard guard(_session_mutex);
        __atomic_store_n(&_wm_window, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&_bare_console, false, __ATOMIC_RELEASE);
        _wm_session = -1;
        if (_window) request(abi::WmOp::kDestroyWindow);
        if (_session >= 0) usr::ring_call(_present_ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(_session), 0, 0, 0, 1));
        _session = -1, _window = 0;
    }
    _drm.destroy(_surface);
    _surface = _width = _height = _surf_w = _surf_h = 0, _gpu_scale = false;
}

void Window::close_input() {
    if (_kbd_fd >= 0) {
        usr::ring_call(_event_ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(_kbd_fd), 0, 0, 0, 1));
        _kbd_fd = -1;
    }
    if (_mouse_fd >= 0) {
        usr::ring_call(_event_ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(_mouse_fd), 0, 0, 0, 1));
        _mouse_fd = -1;
    }
    _kbd_tried = _kbd_escape = _mouse_tried = _mouse_has_pos = false;
}

void Window::hide() {
    close_input();
    bool join = false;
    {
        Guard guard(_mutex);
        __atomic_store_n(&_shown_flag, false, __ATOMIC_RELEASE);
        _has_pending = false;
        if (_started) _quit = true, join = true;
    }
    if (join) {
        _wake.signal();
        _thread.join();
    } else {
        close_drm();
    }
    Guard guard(_mutex);
    _quit = false;
}

// A window has the usual size of the mode; without a desktop and with kComposite, scales aspect-preserving to fullscreen.
void Window::fit(Picture& p, uint32_t& out_w, uint32_t& out_h) const {
    if (!_drm.width || !p.width || !p.height || !p.sx || !p.sy) {
        out_w = p.width * p.sx, out_h = p.height * p.sy;
        return;
    }
    if (_session < 0 && (_drm.caps & abi::kDrmCapComposite)) {
        const uint32_t nom_w = p.width * p.sx, nom_h = p.height * p.sy;
        // Classic VGA modes (320x200, 640x350, 640x400, 720x400) were displayed at 4:3 on CRTs.
        const bool crt43 = (nom_w == 640u && (nom_h == 350u || nom_h == 400u)) || (nom_w == 720u && nom_h == 400u);
        const uint32_t aw = crt43 ? 4u : nom_w, ah = crt43 ? 3u : nom_h;
        if (uint64_t{_drm.width} * ah > uint64_t{_drm.height} * aw) {
            out_h = _drm.height;
            out_w = static_cast<uint32_t>(uint64_t{_drm.height} * aw / ah);
        } else {
            out_w = _drm.width;
            out_h = static_cast<uint32_t>(uint64_t{_drm.width} * ah / aw);
        }
        return;
    }
    while ((p.width * p.sx > _drm.width || p.height * p.sy > _drm.height) && (p.sx > 1 || p.sy > 1)) p.sx = (p.sx + 1u) / 2u, p.sy = (p.sy + 1u) / 2u;
    const uint32_t x = _drm.width / (p.width * p.sx), y = _drm.height / (p.height * p.sy), n = x < y ? x : y;
    if (_session < 0 && n > 1) p.sx *= n, p.sy *= n;
    out_w = p.width * p.sx, out_h = p.height * p.sy;
}

// Uploads the rows that differ from the last frame directly into bulk SHM (1 IPC round-trip per frame).
bool Window::draw(const Picture& p) {
    if (_fresh || _shown.size() != p.pixels.size()) _shown.assign(p.pixels.size(), ~0u);
    _fresh = false;
    bool any = false;
    uint32_t dirty_y0 = p.height, dirty_y1 = 0;
    const uint32_t ux = _gpu_scale ? 1u : p.sx, uy = _gpu_scale ? 1u : p.sy;
    const size_t row_bytes = p.width * sizeof(uint32_t), dst_row_bytes = _surf_w * sizeof(uint32_t);
    auto same = [&](uint32_t y) { return !memcmp(&_shown[size_t{y} * p.width], &p.pixels[size_t{y} * p.width], row_bytes); };
    for (uint32_t y = 0; y < p.height; ++y) {
        if (same(y)) continue;
        uint32_t end = y + 1;
        while (end < p.height && !same(end)) ++end;
        const size_t from = size_t{y} * p.width, count = size_t{end - y} * p.width;
        memcpy(&_shown[from], &p.pixels[from], count * sizeof(uint32_t));
        if (y < dirty_y0) dirty_y0 = y;
        if (end > dirty_y1) dirty_y1 = end;
        for (uint32_t cur = y; cur < end;) {
            uint32_t out_h = (end - cur) * uy;
            uint8_t* const raw = _drm.begin_tex_write(_surface, kFormat, 0, cur * uy, _surf_w, out_h, uy);
            if (!raw) {
                // Single scaled source row exceeds one kTexWrite band; fall back to chunked write.
                _scaled.resize(size_t{_surf_w} * uy);
                uint32_t* to = _scaled.data();
                const uint32_t* const src = &p.pixels[size_t{cur} * p.width];
                for (uint32_t x = 0; x < p.width; ++x)
                    for (uint32_t i = 0; i < ux; ++i) *to++ = src[x];
                for (uint32_t i = 1; i < uy; ++i, to += _surf_w) memcpy(to, _scaled.data(), dst_row_bytes);
                if (!_drm.write(_surface, kFormat, 0, cur * uy, _surf_w, uy, _scaled.data(), static_cast<uint32_t>(dst_row_bytes))) return false;
                ++cur;
                continue;
            }
            const uint32_t src_rows = out_h / uy;
            uint32_t* to = reinterpret_cast<uint32_t*>(raw);
            const uint32_t stop_r = cur + src_rows;
            if (ux == 1 && uy == 1) {
                memcpy(to, &p.pixels[size_t{cur} * p.width], size_t{src_rows} * row_bytes);
            } else if (ux == 2) {
                for (uint32_t r = cur; r < stop_r; ++r) {
                    const uint32_t* const src = &p.pixels[size_t{r} * p.width];
                    uint32_t* const row0 = to;
                    uint32_t x = 0;
                    for (; x + 4u <= p.width; x += 4u, to += 8u) {
                        const uint32_t c0 = src[x], c1 = src[x + 1u], c2 = src[x + 2u], c3 = src[x + 3u];
                        to[0] = c0, to[1] = c0, to[2] = c1, to[3] = c1, to[4] = c2, to[5] = c2, to[6] = c3, to[7] = c3;
                    }
                    for (; x < p.width; ++x, to += 2u) to[0] = to[1] = src[x];
                    for (uint32_t i = 1; i < uy; ++i, to += _surf_w) memcpy(to, row0, dst_row_bytes);
                }
            } else {
                for (uint32_t r = cur; r < stop_r; ++r) {
                    const uint32_t* const src = &p.pixels[size_t{r} * p.width];
                    uint32_t* const row0 = to;
                    if (ux == 1) memcpy(to, src, row_bytes), to += _surf_w;
                    else
                        for (uint32_t x = 0; x < p.width; ++x)
                            for (uint32_t i = 0; i < ux; ++i) *to++ = src[x];
                    for (uint32_t i = 1; i < uy; ++i, to += _surf_w) memcpy(to, row0, dst_row_bytes);
                }
            }
            cur = stop_r;
        }
        any = true;
        y = end;
    }
    if (!any) return true;
    if (_window) return _drm.submit() == 0 && request(abi::WmOp::kCommit) == 0;
    const uint32_t w = _width < _drm.width ? _width : _drm.width, h = _height < _drm.height ? _height : _drm.height;
    const uint32_t x = (_drm.width - w) / 2u, y0 = (_drm.height - h) / 2u;
    const uint32_t dy0 = _gpu_scale ? static_cast<uint32_t>(uint64_t{dirty_y0} * h / p.height) : dirty_y0 * p.sy;
    const uint32_t dy1_raw = _gpu_scale ? static_cast<uint32_t>((uint64_t{dirty_y1} * h + p.height - 1u) / p.height) : dirty_y1 * p.sy;
    const uint32_t dy = dy0 < h ? dy0 : h, dy1 = dy1_raw < h ? dy1_raw : h, dh = dy1 > dy ? dy1 - dy : 0u;
    if (dh) {
        if (_gpu_scale) {
            const bool hw_linear = (_drm.caps & abi::kDrmCapCompositeHw) != 0 && ((w % p.width) != 0 || (h % p.height) != 0);
            const uint32_t flags = hw_linear ? abi::kCompLinear : 0u;
            // Clip to the dirty band while passing the full quad so sub-pixel sampling stays exact across partial updates.
            _drm.begin(abi::GpuCmdOp::kComposite);
            _drm.put(abi::kDrmHandleScanout, _surface, abi::kPipeNone, static_cast<uint32_t>(abi::CompOp::kSrc), flags, 0u, 0xffffffffu,
                     x, y0 + dy, w, dh);
            _drm.put(x, y0, w, h, 0u, 0u, p.width, p.height);
            _drm.end();
        } else {
            _drm.begin(abi::GpuCmdOp::kBlit2d);
            _drm.put(abi::kDrmHandleScanout, _surface, x, y0 + dy, 0u, dy, w, dh);
            _drm.end();
        }
        _drm.begin(abi::GpuCmdOp::kPresent);
        _drm.put(abi::kDrmHandleScanout, x, y0 + dy, w, dh, 0u);
        _drm.end();
    }
    return _drm.submit() == 0;
}

bool Window::present_one(Picture& p) {
    if (__atomic_load_n(&_failed, __ATOMIC_ACQUIRE) || !_drm.open(2u << 20)) return fail();
    if (!_surface) connect();
    uint32_t width = 0, height = 0;
    fit(p, width, height);
    if (!width || !height) return true;
    const bool want_gpu_scale = _session < 0 && (_drm.caps & abi::kDrmCapComposite) != 0 && (p.width != width || p.height != height);
    const uint32_t want_sw = want_gpu_scale ? p.width : width;
    const uint32_t want_sh = want_gpu_scale ? p.height : height;
    return (((_surface && width == _width && height == _height && want_sw == _surf_w && want_sh == _surf_h) ||
             open(width, height, p.width, p.height)) &&
            draw(p)) ||
           fail();
}

void Window::present_loop() {
    Picture cur{};
    for (;;) {
        const uint32_t seen = _wake.count();
        {
            Guard guard(_mutex);
            if (_quit) break;
            if (!_has_pending) {
                // Unlock before waiting on futex.
            } else {
                cur.width = _pending.width, cur.height = _pending.height, cur.sx = _pending.sx, cur.sy = _pending.sy;
                cur.pixels.swap(_pending.pixels);
                _has_pending = false;
                goto have_frame;
            }
        }
        _wake.wait(seen);
        continue;
    have_frame:
        const bool ok = present_one(cur);
        Guard guard(_mutex);
        _pic_w = cur.width, _pic_h = cur.height, _last_sx = cur.sx, _last_sy = cur.sy;
        if (_free_pixels.capacity() < cur.pixels.capacity()) _free_pixels.swap(cur.pixels);
        if (!ok) __atomic_store_n(&_shown_flag, false, __ATOMIC_RELEASE);
    }
    close_drm();
    Guard guard(_mutex);
    _started = false;
}

bool Window::show(Picture& p, bool consume) {
    if (__atomic_load_n(&_failed, __ATOMIC_ACQUIRE)) return false;
    bool run_sync = false;
    {
        Guard guard(_mutex);
        if (__atomic_load_n(&_failed, __ATOMIC_ACQUIRE)) return false;
        _pending.width = p.width, _pending.height = p.height, _pending.sx = p.sx, _pending.sy = p.sy;
        _pic_w = p.width, _pic_h = p.height;
        if (consume) {
            _pending.pixels.swap(p.pixels);
            if (!_free_pixels.empty() || _free_pixels.capacity() > p.pixels.capacity()) p.pixels.swap(_free_pixels);
        } else {
            _pending.pixels.resize(p.pixels.size());
            if (!p.pixels.empty()) memcpy(_pending.pixels.data(), p.pixels.data(), p.pixels.size() * sizeof(uint32_t));
        }
        _has_pending = true;
        __atomic_store_n(&_shown_flag, true, __ATOMIC_RELEASE);
        if (_last_sx && _last_sy) p.sx = _last_sx, p.sy = _last_sy;
        if (!_started) {
            _quit = false;
            _started = _thread.start<Window, &Window::present_loop>(*this);
            if (!_started) run_sync = true, _has_pending = false;
        }
    }
    if (run_sync) return present_one(_pending);
    _wake.signal(1);
    return true;
}

bool Window::fail() {
    close_drm();
    if (!__atomic_exchange_n(&_failed, true, __ATOMIC_ACQ_REL)) fputs("\r\nvrtl: cannot show the screen: is gpu-srv running?\r\n", stderr);
    __atomic_store_n(&_shown_flag, false, __ATOMIC_RELEASE);
    return false;
}

} // namespace vrtl
