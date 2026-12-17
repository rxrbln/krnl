// SDL3 input driver for krnl's multiplexed HID devices.
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/input.h"
#include "libc/fcntl.h"
#include "libc/unistd.h"

extern "C" {
#include "SDL_internal.h"
#include "video/SDL_sysvideo.h"
#include "events/SDL_keyboard_c.h"
#include "events/SDL_mouse_c.h"
#include "events/scancodes_linux.h"
}

namespace {
int keyboard = -1;
int mouse = -1;
int display_size[2];
Uint64 retry_at;
int last_abs[2] = {-1, -1};

void open_devices() {
    if (keyboard < 0) {
        keyboard = open("/dev/kbd", O_RDONLY | O_NONBLOCK | O_EXCL | O_CLOEXEC);
        if (keyboard >= 0) SDL_AddKeyboard(SDL_DEFAULT_KEYBOARD_ID, "krnl keyboard");
    }
    if (mouse < 0) {
        mouse = open("/dev/mouse", O_RDONLY | O_NONBLOCK | O_EXCL | O_CLOEXEC);
        if (mouse >= 0) SDL_AddMouse(SDL_DEFAULT_MOUSE_ID, "krnl mouse");
    }
    retry_at = SDL_GetTicks() + 1000;
}

SDL_Scancode scancode(Uint16 code) {
    // PS/2 strips the E0 prefix, so navigation shares codes with the keypad.
    // Follow krnl's console convention. VirtIO also sends full evdev codes.
    switch (code) {
    case 71: return SDL_SCANCODE_HOME;
    case 72: return SDL_SCANCODE_UP;
    case 73: return SDL_SCANCODE_PAGEUP;
    case 75: return SDL_SCANCODE_LEFT;
    case 77: return SDL_SCANCODE_RIGHT;
    case 79: return SDL_SCANCODE_END;
    case 80: return SDL_SCANCODE_DOWN;
    case 81: return SDL_SCANCODE_PAGEDOWN;
    case 82: return SDL_SCANCODE_INSERT;
    case 83: return SDL_SCANCODE_DELETE;
    default:
        return code < SDL_arraysize(linux_scancode_table) ? linux_scancode_table[code] : SDL_SCANCODE_UNKNOWN;
    }
}

void dispatch(SDL_Window* window, const abi::InputEvent& ev) {
    constexpr SDL_MouseID id = SDL_DEFAULT_MOUSE_ID;
    switch (static_cast<abi::InputEvType>(ev.type)) {
    case abi::InputEvType::kKey:
        // SDL maintains left/right modifier and repeat state from the key transitions.
        SDL_SendKeyboardKey(0, SDL_DEFAULT_KEYBOARD_ID, ev.code, scancode(ev.code), ev.value != 0);
        if (ev.value && ev.ascii >= 32 && ev.ascii < 127 && !(ev.mods & (abi::kModCtrl | abi::kModAlt))) {
            const char text[] = {static_cast<char>(ev.ascii), 0};
            SDL_SendKeyboardText(text);
        }
        break;
    case abi::InputEvType::kBtn: {
        constexpr Uint8 buttons[] = {SDL_BUTTON_LEFT, SDL_BUTTON_RIGHT, SDL_BUTTON_MIDDLE,
                                     SDL_BUTTON_X1, SDL_BUTTON_X2};
        if (ev.code < SDL_arraysize(buttons)) SDL_SendMouseButton(0, window, id, buttons[ev.code], ev.value != 0);
        break;
    }
    case abi::InputEvType::kRel:
        if (ev.code < 2) {
            SDL_SendMouseMotion(0, window, id, true, ev.code == 0 ? ev.value : 0, ev.code == 1 ? ev.value : 0);
        } else if (ev.code < 4) {
            SDL_SendMouseWheel(0, window, id, ev.code == 3 ? ev.value : 0, ev.code == 2 ? ev.value : 0,
                               SDL_MOUSEWHEEL_NORMAL);
        }
        break;
    case abi::InputEvType::kAbs:
        if (ev.code < 2) {
            const float scale = ((ev.code ? window->h : window->w) - 1) / 65535.0f;
            const int previous = last_abs[ev.code];
            last_abs[ev.code] = ev.value;
            if (SDL_GetRelativeMouseMode()) {
                // A tablet reports positions even when the app asks for deltas.
                if (previous < 0) break;
                const float delta = (ev.value - previous) * scale;
                SDL_SendMouseMotion(0, window, id, true, ev.code ? 0 : delta, ev.code ? delta : 0);
            } else {
                float xy[2];
                SDL_GetMouseState(&xy[0], &xy[1]);
                xy[ev.code] = ev.value * ((display_size[ev.code] - 1) / 65535.0f) - (ev.code ? window->y : window->x);
                SDL_SendMouseMotion(0, window, id, false, xy[0], xy[1]);
            }
        }
        break;
    case abi::InputEvType::kSync:
        break;
    }
}

void pump(SDL_Window* window, int fd) {
    if (fd < 0) return;
    // Bound work per pump to one HID queue so continuous motion cannot starve the app.
    abi::InputEvent events[64];
    const ssize_t bytes = read(fd, events, sizeof(events));
    if (bytes <= 0) return;
    for (size_t i = 0; i < static_cast<size_t>(bytes) / sizeof(events[0]); ++i) {
        dispatch(window, events[i]);
    }
}

bool set_relative_mode(bool) {
    // HID already supplies raw deltas. SDL handles scaling and cursor constraints.
    return true;
}
} // namespace

extern "C" void KRNL_InitInput(int width, int height) {
    display_size[0] = width;
    display_size[1] = height;
    SDL_GetMouse()->SetRelativeMouseMode = set_relative_mode;
    open_devices();
}

extern "C" void KRNL_PumpEvents(SDL_VideoDevice* device) {
    if (!device->windows) return;
    if ((keyboard < 0 || mouse < 0) && SDL_GetTicks() >= retry_at) open_devices();
    pump(device->windows, keyboard);
    pump(device->windows, mouse);
}

extern "C" void KRNL_QuitInput(void) {
    // SDL shuts down the keyboard and mouse subsystems before the video driver.
    if (keyboard >= 0) close(keyboard);
    if (mouse >= 0) close(mouse);
    keyboard = mouse = -1;
    last_abs[0] = last_abs[1] = -1;
}
