// vrtl: Win32 user32.dll, gdi32.dll, winmm.dll & wsock32.dll
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "win.h"

#include "libc/arpa/inet.h"
#include "libc/errno.h"
#include "libc/netinet/in.h"
#include "libc/poll.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/sys/socket.h"
#include "libc/unistd.h"

namespace vrtl {

namespace {

constexpr uint32_t kWmCreate      = 0x0001u;
constexpr uint32_t kWmPaint       = 0x000Fu;
constexpr uint32_t kWmClose       = 0x0010u;
constexpr uint32_t kWmQuit        = 0x0012u;
constexpr uint32_t kWmKeyDown     = 0x0100u;
constexpr uint32_t kWmKeyUp       = 0x0101u;
constexpr uint32_t kWmChar        = 0x0102u;
constexpr uint32_t kWmMouseMove   = 0x0200u;
constexpr uint32_t kWmLButtonDown = 0x0201u;
constexpr uint32_t kWmLButtonUp   = 0x0202u;
constexpr uint32_t kWmRButtonDown = 0x0204u;
constexpr uint32_t kWmRButtonUp   = 0x0205u;

// Map Linux/krnl evdev keycode to Win32 Virtual Key (VK_*)
uint8_t evdev_to_vk(int32_t code) {
    static constexpr uint8_t kMap[128] = {
        0, 0x1B, '1', '2', '3', '4', '5', '6', '7', '8', '9', '0', 0xBD, 0xBB, 0x08, 0x09,
        'Q', 'W', 'E', 'R', 'T', 'Y', 'U', 'I', 'O', 'P', 0xDB, 0xDD, 0x0D, 0x11, 'A', 'S',
        'D', 'F', 'G', 'H', 'J', 'K', 'L', 0xBA, 0xDE, 0xC0, 0x10, 0xDC, 'Z', 'X', 'C', 'V',
        'B', 'N', 'M', 0xBC, 0xBE, 0xBF, 0x10, 0x6A, 0x12, 0x20, 0x14, 0x70, 0x71, 0x72, 0x73, 0x74,
        0x75, 0x76, 0x77, 0x78, 0x79, 0x90, 0x91, 0x67, 0x68, 0x69, 0x6D, 0x64, 0x65, 0x66, 0x6B, 0x61,
        0x62, 0x63, 0x60, 0x6E, 0, 0, 0, 0x7A, 0x7B, 0, 0, 0, 0, 0, 0, 0,
        0x0D, 0x11, 0x6F, 0x2C, 0x12, 0, 0x24, 0x26, 0x21, 0x25, 0x27, 0x23, 0x28, 0x22, 0x2D, 0x2E,
    };
    if (code >= 0 && code < 128) return kMap[code];
    return 0;
}

} // namespace

void Win::pump_window_events() {
    if (!_window) return;
    _window->events([&](const abi::WmEvent& e) {
        const uint32_t now_ms = tick_ms();
        if (e.type == static_cast<uint16_t>(abi::WmEvType::kClose)) {
            if (_main_hwnd) _msg_queue.push_back({_main_hwnd, kWmClose, 0, 0, now_ms, _cursor_x, _cursor_y});
            _quit_posted = true;
            _quit_code = 0;
            return;
        }
        if (e.type == static_cast<uint16_t>(abi::WmEvType::kKey)) {
            const uint8_t vk = evdev_to_vk(e.a);
            const bool down = e.b != 0;
            if (vk) _key_state[vk] = down ? 0x80u : 0x00u;
            if (_main_hwnd && vk) {
                _msg_queue.push_back({_main_hwnd, down ? kWmKeyDown : kWmKeyUp, vk, 1u, now_ms, _cursor_x, _cursor_y});
                if (down && e.c >= 0x20 && e.c < 0x7F) {
                    _msg_queue.push_back({_main_hwnd, kWmChar, static_cast<uint32_t>(e.c), 1u, now_ms, _cursor_x, _cursor_y});
                }
            }
            return;
        }
        if (e.type == static_cast<uint16_t>(abi::WmEvType::kPointerMove)) {
            _cursor_x = e.a;
            _cursor_y = e.b;
            const uint32_t lp = (static_cast<uint32_t>(_cursor_y & 0xFFFF) << 16) | static_cast<uint32_t>(_cursor_x & 0xFFFF);
            if (_main_hwnd) _msg_queue.push_back({_main_hwnd, kWmMouseMove, 0, lp, now_ms, _cursor_x, _cursor_y});
            return;
        }
        if (e.type == static_cast<uint16_t>(abi::WmEvType::kPointerBtn)) {
            _cursor_x = e.c;
            _cursor_y = e.d;
            const bool down = e.b != 0;
            const uint32_t lp = (static_cast<uint32_t>(_cursor_y & 0xFFFF) << 16) | static_cast<uint32_t>(_cursor_x & 0xFFFF);
            uint32_t msg = 0;
            if (e.a == 0) { msg = down ? kWmLButtonDown : kWmLButtonUp; _key_state[0x01] = down ? 0x80u : 0u; }
            else if (e.a == 1) { msg = down ? kWmRButtonDown : kWmRButtonUp; _key_state[0x02] = down ? 0x80u : 0u; }
            if (_main_hwnd && msg) _msg_queue.push_back({_main_hwnd, msg, down ? 1u : 0u, lp, now_ms, _cursor_x, _cursor_y});
        }
    });
}

uint32_t Win::api_def_wndproc(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t msg = arg(regs, 1);
    if (msg == kWmClose) {
        _quit_posted = true;
        _quit_code = 0;
    }
    return 0;
}

void Win::register_user32() {
    auto u = [&](const char* name, uint8_t n, ApiFn fn, bool is_cdecl = false) {
        return register_api("user32.dll", name, 0, n, fn, is_cdecl);
    };
    _def_wndproc_va = u("DefWindowProcA", 4, &Win::api_def_wndproc);
    u("RegisterClassA",      1, &Win::u32_register_class_a);
    u("RegisterClassExA",    1, &Win::u32_register_class_ex_a);
    u("CreateWindowExA",    12, &Win::u32_create_window_ex_a);
    u("DestroyWindow",       1, &Win::u32_destroy_window);
    u("ShowWindow",          2, &Win::u32_show_window);
    u("UpdateWindow",        1, &Win::u32_update_window);
    u("PeekMessageA",        5, &Win::u32_peek_message_a);
    u("GetMessageA",         4, &Win::u32_get_message_a);
    u("TranslateMessage",    1, &Win::u32_translate_message);
    u("DispatchMessageA",    1, &Win::u32_dispatch_message_a);
    u("SendMessageA",        4, &Win::u32_send_message_a);
    u("PostMessageA",        4, &Win::u32_post_message_a);
    u("PostQuitMessage",     1, &Win::u32_post_quit_message);
    u("GetClientRect",       2, &Win::u32_get_client_rect);
    u("GetWindowRect",       2, &Win::u32_get_window_rect);
    u("AdjustWindowRect",    3, &Win::u32_adjust_window_rect);
    u("GetSystemMetrics",    1, &Win::u32_get_system_metrics);
    u("GetAsyncKeyState",    1, &Win::u32_get_async_key_state);
    u("GetKeyState",         1, &Win::u32_get_async_key_state);
    u("GetCursorPos",        1, &Win::u32_get_cursor_pos);
    u("SetCursorPos",        2, &Win::u32_set_cursor_pos);
    u("ShowCursor",          1, &Win::u32_show_cursor);
    u("MessageBoxA",         4, &Win::u32_message_box_a);
    u("GetDC",               1, &Win::u32_get_dc);
    u("ReleaseDC",           2, &Win::u32_release_dc);
    u("BeginPaint",          2, &Win::u32_begin_paint);
    u("EndPaint",            2, &Win::u32_end_paint);
    u("GetActiveWindow",     0, &Win::u32_get_active_window);
    u("GetForegroundWindow", 0, &Win::u32_get_active_window);
    u("SetForegroundWindow", 1, &Win::k32_ret_one);
    u("SetFocus",            1, &Win::u32_get_active_window);
    u("SetCapture",          1, &Win::u32_get_active_window);
    u("ReleaseCapture",      0, &Win::k32_ret_one);
    u("LoadCursorA",         2, &Win::k32_ret_one);
    u("LoadIconA",           2, &Win::k32_ret_one);
    u("SetCursor",           1, &Win::k32_ret_one);
    u("SetWindowLongA",      3, &Win::u32_set_window_long_a);
    u("GetWindowLongA",      2, &Win::u32_get_window_long_a);
    u("wsprintfA",           0, &Win::u32_wsprintf_a, true);
}

void Win::register_gdi32() {
    auto g = [&](const char* name, uint8_t n, ApiFn fn) { register_api("gdi32.dll", name, 0, n, fn); };
    g("GetStockObject",      1, &Win::gdi_get_stock_object);
    g("CreateCompatibleDC",  1, &Win::gdi_create_compat_dc);
    g("DeleteDC",            1, &Win::gdi_delete_dc);
    g("CreateDIBSection",    6, &Win::gdi_create_dib_section);
    g("SelectObject",        2, &Win::gdi_select_object);
    g("DeleteObject",        1, &Win::gdi_delete_object);
    g("BitBlt",              9, &Win::gdi_bit_blt);
    g("GetDeviceCaps",       2, &Win::gdi_get_device_caps);
}

void Win::register_winmm() {
    auto m = [&](const char* name, uint8_t n, ApiFn fn) { register_api("winmm.dll", name, 0, n, fn); };
    m("timeGetTime",         0, &Win::mm_time_get_time);
    m("timeBeginPeriod",     1, &Win::k32_ret_zero);
    m("timeEndPeriod",       1, &Win::k32_ret_zero);
    m("mciSendCommandA",     4, &Win::mm_mci_send_command_a);
    m("auxGetNumDevs",       0, &Win::k32_ret_zero);
    m("waveOutGetNumDevs",   0, &Win::k32_ret_one);
}

void Win::register_wsock32() {
    auto reg = [&](const char* dll, const char* name, uint16_t ord, uint8_t n, ApiFn fn) {
        register_api(dll, name, ord, n, fn);
    };
    for (const char* dll : {"wsock32.dll", "ws2_32.dll"}) {
        reg(dll, "WSAStartup",       115, 2, &Win::ws_startup);
        reg(dll, "WSACleanup",       116, 0, &Win::ws_cleanup);
        reg(dll, "WSAGetLastError",  111, 0, &Win::ws_get_last_error);
        reg(dll, "socket",            23, 3, &Win::ws_socket);
        reg(dll, "closesocket",        3, 1, &Win::ws_closesocket);
        reg(dll, "bind",               2, 3, &Win::ws_bind);
        reg(dll, "listen",            13, 2, &Win::ws_listen);
        reg(dll, "accept",             1, 3, &Win::ws_accept);
        reg(dll, "connect",            4, 3, &Win::ws_connect);
        reg(dll, "send",              19, 4, &Win::ws_send);
        reg(dll, "recv",              16, 4, &Win::ws_recv);
        reg(dll, "sendto",            20, 6, &Win::ws_sendto);
        reg(dll, "recvfrom",          17, 6, &Win::ws_recvfrom);
        reg(dll, "htons",              9, 1, &Win::ws_htons);
        reg(dll, "ntohs",             15, 1, &Win::ws_htons);
        reg(dll, "htonl",              8, 1, &Win::ws_htonl);
        reg(dll, "ntohl",             14, 1, &Win::ws_htonl);
        reg(dll, "inet_addr",         11, 1, &Win::ws_inet_addr);
    }
}

// --- user32 ---

uint32_t Win::u32_register_class_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t wc = arg(regs, 0);
    if (!wc) return 0;
    WinClass c;
    c.style = rd32(wc + 0u);
    c.wndproc = rd32(wc + 4u);
    c.hinstance = rd32(wc + 16u);
    c.hbrush = rd32(wc + 28u);
    c.name = to_lower(read_cstr(rd32(wc + 36u)));
    if (c.name.empty()) c.name = "class";
    _classes[c.name] = c;
    return 0xC001u; // non-zero ATOM
}

uint32_t Win::u32_register_class_ex_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t wc = arg(regs, 0);
    if (!wc) return 0;
    WinClass c;
    c.style = rd32(wc + 4u);
    c.wndproc = rd32(wc + 8u);
    c.hinstance = rd32(wc + 20u);
    c.hbrush = rd32(wc + 32u);
    c.name = to_lower(read_cstr(rd32(wc + 40u)));
    if (c.name.empty()) c.name = "class";
    _classes[c.name] = c;
    return 0xC002u;
}

uint32_t Win::u32_create_window_ex_a(Machine&, abi::x86::VmRegs& regs) {
    auto w = std::make_unique<WinWnd>();
    w->ex_style = arg(regs, 0);
    w->class_name = to_lower(read_cstr(arg(regs, 1)));
    w->title = read_cstr(arg(regs, 2));
    w->style = arg(regs, 3);
    w->x = static_cast<int32_t>(arg(regs, 4));
    w->y = static_cast<int32_t>(arg(regs, 5));
    const int32_t width = static_cast<int32_t>(arg(regs, 6));
    const int32_t height = static_cast<int32_t>(arg(regs, 7));
    w->w = (width > 0 && width <= 4096) ? width : 640;
    w->h = (height > 0 && height <= 4096) ? height : 480;
    const auto it = _classes.find(w->class_name);
    w->wndproc = (it != _classes.end() && it->second.wndproc) ? it->second.wndproc : _def_wndproc_va;
    const uint32_t wndproc = w->wndproc;

    HandleObj o;
    o.kind = HandleKind::kWindow;
    o.wnd = std::move(w);
    const uint32_t hwnd = alloc_handle(std::move(o));
    if (!_main_hwnd) _main_hwnd = hwnd;

    // Invoke WM_CREATE synchronously if the window has a guest WndProc, preserving hwnd as CreateWindowExA return value
    if (wndproc && wndproc != _def_wndproc_va) {
        regs.rax = hwnd;
        const uint32_t cb_args[4] = {hwnd, kWmCreate, 0u, 0u};
        invoke_callback(regs, wndproc, cb_args, 4u, true);
    }
    return hwnd;
}

uint32_t Win::u32_destroy_window(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hwnd = arg(regs, 0);
    if (hwnd == _main_hwnd) _main_hwnd = 0;
    (void)close_handle(hwnd);
    return 1u;
}

uint32_t Win::u32_show_window(Machine&, abi::x86::VmRegs& regs) {
    if (HandleObj* o = get_handle(arg(regs, 0), HandleKind::kWindow); o && o->wnd) {
        o->wnd->visible = arg(regs, 1) != 0;
        return 1u;
    }
    return 0;
}

uint32_t Win::u32_update_window(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hwnd = arg(regs, 0);
    if (HandleObj* o = get_handle(hwnd, HandleKind::kWindow); o && o->wnd) {
        _msg_queue.push_back({hwnd, kWmPaint, 0, 0, tick_ms(), _cursor_x, _cursor_y});
        return 1u;
    }
    return 0;
}

uint32_t Win::u32_peek_message_a(Machine&, abi::x86::VmRegs& regs) {
    pump_window_events();
    mix_dsound_audio();
    const uint32_t msg_va = arg(regs, 0), remove = arg(regs, 4);
    if (_msg_queue.empty()) {
        if (_quit_posted) {
            _quit_posted = false;
            _msg_queue.push_back({_main_hwnd, kWmQuit, _quit_code, 0, tick_ms(), _cursor_x, _cursor_y});
        } else {
            return 0u;
        }
    }
    const WinMsg m = _msg_queue.front();
    if (remove & 1u /* PM_REMOVE */) _msg_queue.erase(_msg_queue.begin());
    if (msg_va) {
        wr32(msg_va + 0u, m.hwnd);
        wr32(msg_va + 4u, m.msg);
        wr32(msg_va + 8u, m.wparam);
        wr32(msg_va + 12u, m.lparam);
        wr32(msg_va + 16u, m.time);
        wr32(msg_va + 20u, static_cast<uint32_t>(m.pt_x));
        wr32(msg_va + 24u, static_cast<uint32_t>(m.pt_y));
    }
    return 1u;
}

uint32_t Win::u32_get_message_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t msg_va = arg(regs, 0);
    while (_msg_queue.empty() && !_quit_posted) {
        pump_window_events();
        mix_dsound_audio();
        if (_msg_queue.empty() && !_quit_posted) poll(nullptr, 0, 5);
    }
    if (_msg_queue.empty() && _quit_posted) {
        _quit_posted = false;
        _msg_queue.push_back({_main_hwnd, kWmQuit, _quit_code, 0, tick_ms(), _cursor_x, _cursor_y});
    }
    const WinMsg m = _msg_queue.front();
    _msg_queue.erase(_msg_queue.begin());
    if (msg_va) {
        wr32(msg_va + 0u, m.hwnd);
        wr32(msg_va + 4u, m.msg);
        wr32(msg_va + 8u, m.wparam);
        wr32(msg_va + 12u, m.lparam);
        wr32(msg_va + 16u, m.time);
        wr32(msg_va + 20u, static_cast<uint32_t>(m.pt_x));
        wr32(msg_va + 24u, static_cast<uint32_t>(m.pt_y));
    }
    return m.msg == kWmQuit ? 0u : 1u;
}

uint32_t Win::u32_translate_message(Machine&, abi::x86::VmRegs&) { return 1u; }

uint32_t Win::u32_dispatch_message_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t msg_va = arg(regs, 0);
    if (!msg_va) return 0;
    const uint32_t hwnd = rd32(msg_va + 0u), msg = rd32(msg_va + 4u), wp = rd32(msg_va + 8u), lp = rd32(msg_va + 12u);
    HandleObj* o = get_handle(hwnd, HandleKind::kWindow);
    if (!o || !o->wnd || !o->wnd->wndproc || o->wnd->wndproc == _def_wndproc_va) return 0;
    const uint32_t cb_args[4] = {hwnd, msg, wp, lp};
    invoke_callback(regs, o->wnd->wndproc, cb_args, 4u, false);
    return 0;
}

uint32_t Win::u32_send_message_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t hwnd = arg(regs, 0), msg = arg(regs, 1), wp = arg(regs, 2), lp = arg(regs, 3);
    HandleObj* o = get_handle(hwnd, HandleKind::kWindow);
    if (!o || !o->wnd || !o->wnd->wndproc || o->wnd->wndproc == _def_wndproc_va) return 0;
    const uint32_t cb_args[4] = {hwnd, msg, wp, lp};
    invoke_callback(regs, o->wnd->wndproc, cb_args, 4u, false);
    return 0;
}

uint32_t Win::u32_post_message_a(Machine&, abi::x86::VmRegs& regs) {
    _msg_queue.push_back({arg(regs, 0), arg(regs, 1), arg(regs, 2), arg(regs, 3), tick_ms(), _cursor_x, _cursor_y});
    return 1u;
}

uint32_t Win::u32_post_quit_message(Machine&, abi::x86::VmRegs& regs) {
    _quit_posted = true;
    _quit_code = arg(regs, 0);
    return 0;
}

uint32_t Win::u32_get_client_rect(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t rva = arg(regs, 1);
    int32_t w = static_cast<int32_t>(_dd_width), h = static_cast<int32_t>(_dd_height);
    if (HandleObj* o = get_handle(arg(regs, 0), HandleKind::kWindow); o && o->wnd) { w = o->wnd->w; h = o->wnd->h; }
    if (rva) { wr32(rva, 0); wr32(rva + 4u, 0); wr32(rva + 8u, static_cast<uint32_t>(w)); wr32(rva + 12u, static_cast<uint32_t>(h)); }
    return 1u;
}

uint32_t Win::u32_get_window_rect(Machine& m, abi::x86::VmRegs& r) { return u32_get_client_rect(m, r); }
uint32_t Win::u32_adjust_window_rect(Machine&, abi::x86::VmRegs&) { return 1u; }

uint32_t Win::u32_get_system_metrics(Machine&, abi::x86::VmRegs& regs) {
    switch (arg(regs, 0)) {
    case 0u: return _dd_width;  // SM_CXSCREEN
    case 1u: return _dd_height; // SM_CYSCREEN
    default: return 0u;
    }
}

uint32_t Win::u32_get_async_key_state(Machine&, abi::x86::VmRegs& regs) {
    pump_window_events();
    const uint32_t vk = arg(regs, 0) & 0xFFu;
    return (_key_state[vk] & 0x80u) ? 0x8000u : 0u;
}

uint32_t Win::u32_get_cursor_pos(Machine&, abi::x86::VmRegs& regs) {
    pump_window_events();
    const uint32_t pva = arg(regs, 0);
    if (pva) { wr32(pva, static_cast<uint32_t>(_cursor_x)); wr32(pva + 4u, static_cast<uint32_t>(_cursor_y)); }
    return 1u;
}

uint32_t Win::u32_set_cursor_pos(Machine&, abi::x86::VmRegs& regs) {
    _cursor_x = static_cast<int32_t>(arg(regs, 0));
    _cursor_y = static_cast<int32_t>(arg(regs, 1));
    return 1u;
}

uint32_t Win::u32_show_cursor(Machine&, abi::x86::VmRegs& regs) { return arg(regs, 0) ? 0u : 0xFFFFFFFFu; }

uint32_t Win::u32_message_box_a(Machine&, abi::x86::VmRegs& regs) {
    const std::string text = read_cstr(arg(regs, 1));
    const std::string cap  = read_cstr(arg(regs, 2));
    fprintf(stderr, "vrtl[win:MsgBox] [%s]: %s\n", cap.c_str(), text.c_str());
    return 1u; // IDOK
}

uint32_t Win::u32_get_dc(Machine&, abi::x86::VmRegs& regs) {
    HandleObj o; o.kind = HandleKind::kDc; o.aux0 = arg(regs, 0);
    return alloc_handle(std::move(o));
}

uint32_t Win::u32_release_dc(Machine&, abi::x86::VmRegs& regs) {
    return close_handle(arg(regs, 1)) ? 1u : 0u;
}

uint32_t Win::u32_begin_paint(Machine&, abi::x86::VmRegs& regs) {
    HandleObj o; o.kind = HandleKind::kDc; o.aux0 = arg(regs, 0);
    const uint32_t hdc = alloc_handle(std::move(o));
    if (const uint32_t ps = arg(regs, 1)) {
        if (uint8_t* p = gptr(ps, 64u)) memset(p, 0, 64u);
        wr32(ps + 0u, hdc);
    }
    return hdc;
}

uint32_t Win::u32_end_paint(Machine&, abi::x86::VmRegs& regs) {
    if (const uint32_t ps = arg(regs, 1)) (void)close_handle(rd32(ps));
    return 1u;
}

uint32_t Win::u32_get_active_window(Machine&, abi::x86::VmRegs&) { return _main_hwnd; }

uint32_t Win::u32_set_window_long_a(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* o = get_handle(arg(regs, 0), HandleKind::kWindow);
    if (!o || !o->wnd) return 0;
    const int32_t idx = static_cast<int32_t>(arg(regs, 1));
    const uint32_t val = arg(regs, 2);
    if (idx == -4 /* GWL_WNDPROC */) { const uint32_t old = o->wnd->wndproc; o->wnd->wndproc = val; return old; }
    if (idx == -21 /* GWL_USERDATA */) { const uint32_t old = o->wnd->user_data; o->wnd->user_data = val; return old; }
    return 0;
}

uint32_t Win::u32_get_window_long_a(Machine&, abi::x86::VmRegs& regs) {
    HandleObj* o = get_handle(arg(regs, 0), HandleKind::kWindow);
    if (!o || !o->wnd) return 0;
    const int32_t idx = static_cast<int32_t>(arg(regs, 1));
    if (idx == -4) return o->wnd->wndproc;
    if (idx == -21) return o->wnd->user_data;
    if (idx == -16) return o->wnd->style;
    return 0;
}

uint32_t Win::u32_wsprintf_a(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t dst_va = arg(regs, 0), fmt_va = arg(regs, 1);
    const std::string fmt = read_cstr(fmt_va);
    std::string out;
    uint32_t ai = 2u;
    for (size_t i = 0; i < fmt.size(); ++i) {
        if (fmt[i] != '%' || i + 1 >= fmt.size()) { out.push_back(fmt[i]); continue; }
        ++i;
        while (i < fmt.size() && (fmt[i] == '-' || fmt[i] == '0' || (fmt[i] >= '1' && fmt[i] <= '9') || fmt[i] == 'l')) ++i;
        if (i >= fmt.size()) break;
        char tmp[32]{};
        const uint32_t v = arg(regs, ai++);
        switch (fmt[i]) {
        case '%': --ai; out.push_back('%'); break;
        case 's': out += read_cstr(v); break;
        case 'd': case 'i': snprintf(tmp, sizeof(tmp), "%d", static_cast<int32_t>(v)); out += tmp; break;
        case 'u': snprintf(tmp, sizeof(tmp), "%u", v); out += tmp; break;
        case 'x': snprintf(tmp, sizeof(tmp), "%x", v); out += tmp; break;
        case 'X': snprintf(tmp, sizeof(tmp), "%X", v); out += tmp; break;
        case 'c': out.push_back(static_cast<char>(v & 0xFFu)); break;
        default: break;
        }
    }
    return write_cstr(dst_va, 1024u, out);
}

// --- gdi32 ---

uint32_t Win::gdi_get_stock_object(Machine&, abi::x86::VmRegs& regs) { return 0x80000000u | (arg(regs, 0) & 0xFFu); }
uint32_t Win::gdi_create_compat_dc(Machine&, abi::x86::VmRegs&) {
    HandleObj o; o.kind = HandleKind::kDc;
    return alloc_handle(std::move(o));
}
uint32_t Win::gdi_delete_dc(Machine&, abi::x86::VmRegs& regs) { return close_handle(arg(regs, 0)) ? 1u : 0u; }

uint32_t Win::gdi_create_dib_section(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t bmi = arg(regs, 1), ppv = arg(regs, 3);
    const int32_t w = static_cast<int32_t>(rd32(bmi + 4u));
    int32_t h = static_cast<int32_t>(rd32(bmi + 8u));
    const uint16_t bpp = rd16(bmi + 14u);
    if (h < 0) h = -h;
    if (w <= 0 || h <= 0 || w > 4096 || h > 4096) return 0;
    const uint32_t pitch = ((static_cast<uint32_t>(w) * (bpp ? bpp : 8u) + 31u) / 32u) * 4u;
    const uint32_t bits = vm_alloc(0, pitch * static_cast<uint32_t>(h), 4096u);
    if (!bits) return 0;
    if (ppv) wr32(ppv, bits);
    HandleObj o;
    o.kind = HandleKind::kBitmap;
    o.aux0 = bits;
    o.aux1 = static_cast<uint32_t>(w);
    o.aux2 = static_cast<uint32_t>(h);
    return alloc_handle(std::move(o));
}

uint32_t Win::gdi_select_object(Machine&, abi::x86::VmRegs& regs) { return arg(regs, 1); }
uint32_t Win::gdi_delete_object(Machine&, abi::x86::VmRegs& regs) { (void)close_handle(arg(regs, 0)); return 1u; }
uint32_t Win::gdi_bit_blt(Machine&, abi::x86::VmRegs&) { return 1u; }
uint32_t Win::gdi_get_device_caps(Machine&, abi::x86::VmRegs& regs) {
    switch (arg(regs, 1)) {
    case 8u:  return _dd_width;  // HORZRES
    case 10u: return _dd_height; // VERTRES
    case 12u: return _dd_bpp;    // BITSPIXEL
    case 14u: return 1u;         // PLANES
    default:  return 0u;
    }
}

// --- winmm ---

uint32_t Win::mm_time_get_time(Machine&, abi::x86::VmRegs&) { return tick_ms(); }
uint32_t Win::mm_mci_send_command_a(Machine&, abi::x86::VmRegs&) { return 0u; }

// --- wsock32 / ws2_32 ---

uint32_t Win::ws_startup(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t data = arg(regs, 1);
    if (data && gptr(data, 16u)) {
        wr16(data + 0u, 0x0101u);
        wr16(data + 2u, 0x0101u);
        write_cstr(data + 4u, 64u, "krnl vrtl WinSock 1.1");
    }
    return 0u;
}
uint32_t Win::ws_cleanup(Machine&, abi::x86::VmRegs&) { return 0u; }
uint32_t Win::ws_get_last_error(Machine&, abi::x86::VmRegs&) { return _wsa_error; }

uint32_t Win::ws_socket(Machine&, abi::x86::VmRegs& regs) {
    const int fd = ::socket(static_cast<int>(arg(regs, 0)), static_cast<int>(arg(regs, 1)), static_cast<int>(arg(regs, 2)));
    if (fd < 0) { _wsa_error = static_cast<uint32_t>(errno); return 0xFFFFFFFFu; }
    return static_cast<uint32_t>(fd);
}
uint32_t Win::ws_closesocket(Machine&, abi::x86::VmRegs& regs) {
    return ::close(static_cast<int>(arg(regs, 0))) == 0 ? 0u : 0xFFFFFFFFu;
}
uint32_t Win::ws_bind(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t len = arg(regs, 2);
    const uint8_t* sa = gptr(arg(regs, 1), len);
    if (!sa) return 0xFFFFFFFFu;
    return ::bind(static_cast<int>(arg(regs, 0)), reinterpret_cast<const sockaddr*>(sa), len) == 0 ? 0u : 0xFFFFFFFFu;
}
uint32_t Win::ws_listen(Machine&, abi::x86::VmRegs& regs) {
    return ::listen(static_cast<int>(arg(regs, 0)), static_cast<int>(arg(regs, 1))) == 0 ? 0u : 0xFFFFFFFFu;
}
uint32_t Win::ws_accept(Machine&, abi::x86::VmRegs& regs) {
    sockaddr_storage ss{};
    socklen_t sl = sizeof(ss);
    const int cfd = ::accept(static_cast<int>(arg(regs, 0)), reinterpret_cast<sockaddr*>(&ss), &sl);
    if (cfd < 0) return 0xFFFFFFFFu;
    if (const uint32_t ava = arg(regs, 1), lva = arg(regs, 2); ava && lva) {
        const uint32_t cap = rd32(lva);
        const uint32_t n = sl < cap ? sl : cap;
        if (uint8_t* dst = gptr(ava, n)) memcpy(dst, &ss, n);
        wr32(lva, n);
    }
    return static_cast<uint32_t>(cfd);
}
uint32_t Win::ws_connect(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t len = arg(regs, 2);
    const uint8_t* sa = gptr(arg(regs, 1), len);
    if (!sa) return 0xFFFFFFFFu;
    return ::connect(static_cast<int>(arg(regs, 0)), reinterpret_cast<const sockaddr*>(sa), len) == 0 ? 0u : 0xFFFFFFFFu;
}
uint32_t Win::ws_send(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t len = arg(regs, 2);
    const uint8_t* p = gptr(arg(regs, 1), len);
    if (!p) return 0xFFFFFFFFu;
    const ssize_t n = ::send(static_cast<int>(arg(regs, 0)), p, len, static_cast<int>(arg(regs, 3)));
    return n < 0 ? 0xFFFFFFFFu : static_cast<uint32_t>(n);
}
uint32_t Win::ws_recv(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t len = arg(regs, 2);
    uint8_t* p = gptr(arg(regs, 1), len);
    if (!p) return 0xFFFFFFFFu;
    const ssize_t n = ::recv(static_cast<int>(arg(regs, 0)), p, len, static_cast<int>(arg(regs, 3)));
    return n < 0 ? 0xFFFFFFFFu : static_cast<uint32_t>(n);
}
uint32_t Win::ws_sendto(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t len = arg(regs, 2), tolen = arg(regs, 5);
    const uint8_t* p = gptr(arg(regs, 1), len);
    const uint8_t* to = gptr(arg(regs, 4), tolen);
    if (!p || !to) return 0xFFFFFFFFu;
    const ssize_t n = ::sendto(static_cast<int>(arg(regs, 0)), p, len, static_cast<int>(arg(regs, 3)),
                               reinterpret_cast<const sockaddr*>(to), tolen);
    return n < 0 ? 0xFFFFFFFFu : static_cast<uint32_t>(n);
}
uint32_t Win::ws_recvfrom(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t len = arg(regs, 2);
    uint8_t* p = gptr(arg(regs, 1), len);
    if (!p) return 0xFFFFFFFFu;
    sockaddr_storage ss{};
    socklen_t sl = sizeof(ss);
    const ssize_t n = ::recvfrom(static_cast<int>(arg(regs, 0)), p, len, static_cast<int>(arg(regs, 3)),
                                 reinterpret_cast<sockaddr*>(&ss), &sl);
    if (n < 0) return 0xFFFFFFFFu;
    if (const uint32_t fva = arg(regs, 4), lva = arg(regs, 5); fva && lva) {
        const uint32_t cap = rd32(lva), cpy = sl < cap ? sl : cap;
        if (uint8_t* dst = gptr(fva, cpy)) memcpy(dst, &ss, cpy);
        wr32(lva, cpy);
    }
    return static_cast<uint32_t>(n);
}
uint32_t Win::ws_htons(Machine&, abi::x86::VmRegs& regs) {
    const uint16_t v = static_cast<uint16_t>(arg(regs, 0));
    return static_cast<uint16_t>((v >> 8) | (v << 8));
}
uint32_t Win::ws_htonl(Machine&, abi::x86::VmRegs& regs) {
    const uint32_t v = arg(regs, 0);
    return ((v & 0xFFu) << 24) | ((v & 0xFF00u) << 8) | ((v >> 8) & 0xFF00u) | ((v >> 24) & 0xFFu);
}
uint32_t Win::ws_inet_addr(Machine&, abi::x86::VmRegs& regs) {
    return static_cast<uint32_t>(::inet_addr(read_cstr(arg(regs, 0)).c_str()));
}

} // namespace vrtl
