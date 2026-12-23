// Generic PC / Sound Blaster ISA Gameport joystick driver (I/O port 0x201)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/hid_drv.h"
#include "probe.h"
#include "common/klog.h"

namespace hid {
namespace {

#if defined(__i386__) || defined(__x86_64__)

inline uint8_t inb(uint16_t port) {
    uint8_t v = 0;
    asm volatile("inb %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}

inline void outb(uint16_t port, uint8_t val) {
    asm volatile("outb %0, %1" : : "a"(val), "Nd"(port));
}

constexpr uint32_t kMaxDischargeLoops = 4096u;

// Linux/krnl keycodes for the 4 gameport buttons + 4-way digital stick directions.
constexpr uint16_t kBtnCodes[4] = {
    288u, // BTN_TRIGGER / Button 1
    289u, // BTN_THUMB   / Button 2
    290u, // BTN_THUMB2  / Button 3
    291u, // BTN_TOP     / Button 4
};
constexpr uint16_t kKeyLeft  = 105u;
constexpr uint16_t kKeyRight = 106u;
constexpr uint16_t kKeyUp    = 103u;
constexpr uint16_t kKeyDown  = 108u;

struct GameportState {
    GameportDev base{};
    uint16_t io_port = 0;
    uint8_t  prev_buttons = 0;
    uint8_t  prev_dir = 0;
    uint16_t center[4]{512, 512, 512, 512};
    bool     calibrated = false;

    void sample_raw(uint16_t axes[4], uint8_t& buttons) const {
        axes[0] = axes[1] = axes[2] = axes[3] = 0;
        // Trigger 558 quad one-shot timers by writing any byte to the gameport.
        outb(io_port, 0x00u);
        uint8_t v = inb(io_port);
        // Buttons are active-LOW in bits [7:4].
        buttons = static_cast<uint8_t>((~v >> 4) & 0x0Fu);
        for (uint32_t i = 0; i < kMaxDischargeLoops; ++i) {
            v = inb(io_port);
            const uint8_t active = v & 0x0Fu;
            if (active == 0u) break;
            if (active & 0x01u) ++axes[0];
            if (active & 0x02u) ++axes[1];
            if (active & 0x04u) ++axes[2];
            if (active & 0x08u) ++axes[3];
        }
    }

    void poll(const EventSink& sink) {
        if (!io_port) return;
        uint16_t axes[4]{};
        uint8_t buttons = 0;
        sample_raw(axes, buttons);

        for (int i = 0; i < 4; ++i) base.axes[i] = axes[i];
        base.buttons = buttons;

        if (!calibrated) {
            for (int i = 0; i < 4; ++i) {
                if (axes[i] > 0u && axes[i] < kMaxDischargeLoops) center[i] = axes[i];
            }
            calibrated = true;
            prev_buttons = buttons;
            return;
        }

        // Emit button press/release events.
        const uint8_t diff = static_cast<uint8_t>(buttons ^ prev_buttons);
        for (int i = 0; i < 4; ++i) {
            if ((diff & (1u << i)) != 0u && sink.push_kbd) {
                abi::InputEvent ev{};
                ev.type = static_cast<uint16_t>(abi::InputEvType::kKey);
                ev.code = kBtnCodes[i];
                ev.value = (buttons & (1u << i)) ? 1 : 0;
                sink.push_kbd(sink.ctx, ev);
            }
        }
        prev_buttons = buttons;

        // Threshold primary X1/Y1 axes into directional key events (25% deadzone around center).
        const uint16_t dz_x = center[0] / 4u ? (center[0] / 4u) : 16u;
        const uint16_t dz_y = center[1] / 4u ? (center[1] / 4u) : 16u;
        uint8_t dir = 0;
        if (axes[0] > 0u && axes[0] < kMaxDischargeLoops) {
            if (axes[0] + dz_x < center[0]) dir |= 1u;
            else if (axes[0] > center[0] + dz_x) dir |= 2u;
        }
        if (axes[1] > 0u && axes[1] < kMaxDischargeLoops) {
            if (axes[1] + dz_y < center[1]) dir |= 4u;
            else if (axes[1] > center[1] + dz_y) dir |= 8u;
        }
        const uint8_t ddiff = static_cast<uint8_t>(dir ^ prev_dir);
        constexpr uint16_t kDirKeys[4] = {kKeyLeft, kKeyRight, kKeyUp, kKeyDown};
        for (int i = 0; i < 4; ++i) {
            if ((ddiff & (1u << i)) != 0u && sink.push_kbd) {
                abi::InputEvent ev{};
                ev.type = static_cast<uint16_t>(abi::InputEvType::kKey);
                ev.code = kDirKeys[i];
                ev.value = (dir & (1u << i)) ? 1 : 0;
                sink.push_kbd(sink.ctx, ev);
            }
        }
        prev_dir = dir;
    }
};

GameportState g_gp{};

void gp_poll(GameportDev*, const EventSink& sink) {
    g_gp.poll(sink);
}

bool detect_gameport(uint16_t port) {
    outb(port, 0x00u);
    return gameport_discharge([&] { return inb(port); });
}

#endif

} // namespace

GameportDev* probe_gameport_isa(abi::IoRing& ring) {
#if defined(__i386__) || defined(__x86_64__)
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, 5, 237)) != 0) {
        return nullptr;
    }

    constexpr uint16_t kPorts[] = {0x201u, 0x200u};
    for (uint16_t port : kPorts) {
        if (!detect_gameport(port)) continue;
        g_gp = GameportState{};
        g_gp.io_port = port;
        g_gp.base.name = "isa-gameport";
        g_gp.base.hw_present = true;
        g_gp.base.io_port = port;
        g_gp.base.poll = gp_poll;
        usr::KlogLine(ring).s("[gameport] detected ISA gameport io=0x").x(port);
        return &g_gp.base;
    }
    return nullptr;
#else
    (void)ring;
    return nullptr;
#endif
}

} // namespace hid
