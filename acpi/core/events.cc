// ACPI events: fixed buttons, general purpose events and embedded controller queries
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "acpi/core/events.h"
#include "acpi/core/aml_util.h"

namespace acpi {

namespace {

constexpr uint32_t kSciEnable = 1u << 0;                      // PM1 control
constexpr uint32_t kPowerButton = 1u << 8, kSleepButton = 1u << 9; // PM1 status and enable
constexpr uint32_t kRounds = 64;                              // a stuck line must not hold the service

} // namespace

uint32_t Events::read(const Block& b, uint32_t at, uint32_t bytes) {
    uint64_t v = 0;
    return b.len && m_.access(m_.ctx, static_cast<Space>(b.space), b.addr + at, bytes, false, &v) ? static_cast<uint32_t>(v) : 0;
}

void Events::write(const Block& b, uint32_t at, uint32_t bytes, uint32_t v) {
    uint64_t x = v;
    if (b.len) (void)m_.access(m_.ctx, static_cast<Space>(b.space), b.addr + at, bytes, true, &x);
}

bool Events::take_hardware() {
    const Block& c = f_.pm1_control[0];
    if (f_.hw_reduced() || !c.len || (read(c, 0, 2) & kSciEnable)) return true;
    if (!f_.smi_command || !f_.enable) return false;
    uint64_t v = f_.enable;
    if (!m_.access(m_.ctx, kSystemIo, f_.smi_command, 1, true, &v)) return false;
    for (uint32_t ms = 0; ms < 3000; ms += 10) {
        if (read(c, 0, 2) & kSciEnable) return true;
        m_.sleep_us(m_.ctx, 10'000);
    }
    return false;
}

// Status bits are the first half of a block, enable bits the second.
bool Events::locate(uint32_t number, const Block** b, uint32_t* bit) const {
    for (uint32_t i = 0; i < 2; ++i) {
        const uint32_t first = i ? f_.gpe1_base : 0;
        if (!f_.gpe[i].len || number < first || number - first >= f_.gpe[i].len * 4) continue;
        *b = &f_.gpe[i], *bit = number - first;
        return true;
    }
    return false;
}

void Events::set_gpe(uint32_t number, bool on) {
    const Block* b = nullptr;
    uint32_t bit = 0;
    if (!locate(number, &b, &bit)) return;
    const uint32_t at = b->len / 2 + bit / 8, m = 1u << (bit & 7), v = read(*b, at, 1);
    write(*b, at, 1, on ? v | m : v & ~m);
}

bool Events::enable() {
    for (const Block& b : f_.gpe) {
        for (uint32_t i = 0; i < b.len / 2; ++i) write(b, b.len / 2 + i, 1, 0), write(b, i, 1, 0xFF);
    }
    // Events that only wake the machine stay off, except for buttons and the lid.
    usr::Vec<uint32_t> wake;
    each_device(a_, a_.root(), [&](Node* n, uint32_t) {
        Node* const prw = a_.child(n, "_PRW");
        const Ptr p = prw ? a_.eval(prw) : Ptr();
        if (!p || p->type != Type::kPkg || p->items.empty() || p->items[0]->type != Type::kInt) return;
        // A button or lid can share the controller's GPE.
        if (p->items[0]->num == ec_.gpe && p->items.size() >= 2 &&
            p->items[1]->type == Type::kInt && p->items[1]->num >= 3) ec_wakes_s3_ = true;
        if (has_id(a_, n, "PNP0C0C") || has_id(a_, n, "PNP0C0D") || has_id(a_, n, "PNP0C0E")) return;
        wake.push(static_cast<uint32_t>(p->items[0]->num));
    });
    if (ec_.present() && ec_.gpe != ~0u) gpes_.push(Gpe{ec_.gpe, nullptr, true});
    Node* const gpe = a_.find("\\_GPE");
    for (Node* n = gpe ? gpe->child : nullptr; n; n = n->next) {
        const char kind = static_cast<char>(n->name >> 8);
        const int hi = digit(static_cast<uint8_t>(n->name >> 16)), lo = digit(static_cast<uint8_t>(n->name >> 24));
        if (n->obj->type != Type::kMethod || (n->name & 0xFF) != '_' || (kind != 'L' && kind != 'E') || hi < 0 || lo < 0) continue;
        const uint32_t number = static_cast<uint32_t>(hi << 4 | lo);
        bool skip = number == ec_.gpe;
        for (const uint32_t w : wake) skip |= w == number;
        const Block* b = nullptr;
        uint32_t bit = 0;
        if (!skip && locate(number, &b, &bit)) gpes_.push(Gpe{number, n, kind == 'E'});
    }
    for (const Gpe& g : gpes_) set_gpe(g.number, true);
    const uint32_t on = (f_.fixed_power_button() ? kPowerButton : 0) | (f_.fixed_sleep_button() ? kSleepButton : 0);
    for (const Block& b : f_.pm1_event) {
        if (!b.len) continue;
        write(b, 0, 2, kPowerButton | kSleepButton);
        write(b, b.len / 2, 2, on);
    }
    return !gpes_.failed();
}

bool Events::can_check() const {
    return !f_.hw_reduced() && f_.pm1_control[0].len >= 2;
}

// Only restore missing enable bits. Never acknowledge pending events or
// re-run firmware wake methods as part of a health check.
bool Events::check_enables(bool repair) {
    if (!can_check()) return false;
    auto ensure = [&](const Block& b, uint32_t offset, uint32_t width, uint32_t bits, bool writable) {
        uint64_t value = 0;
        const auto space = static_cast<Space>(b.space);
        if (offset + width > b.len || !m_.access(m_.ctx, space, b.addr + offset, width, false, &value))
            return false;
        if ((value & bits) == bits) return true;
        if (!repair || !writable) return false;
        value |= bits;
        return m_.access(m_.ctx, space, b.addr + offset, width, true, &value);
    };
    if (!ensure(f_.pm1_control[0], 0, 2, kSciEnable, false)) return false;
    const uint32_t buttons = (f_.fixed_power_button() ? kPowerButton : 0) |
                             (f_.fixed_sleep_button() ? kSleepButton : 0);
    for (const Block& b : f_.pm1_event)
        if (buttons && b.len && !ensure(b, b.len / 2, 2, buttons, true)) return false;
    for (const Gpe& g : gpes_) {
        if (ec_masked_ && !g.method) continue;
        const Block* b = nullptr;
        uint32_t bit = 0;
        if (!locate(g.number, &b, &bit) ||
            !ensure(*b, b->len / 2 + bit / 8, 1, 1u << (bit & 7), true)) return false;
    }
    return true;
}

void Events::suspend() {
    // Ordinary EC traffic can wake the machine as soon as it enters S3.
    if (!ec_.present() || ec_.gpe == ~0u || ec_wakes_s3_) return;
    set_gpe(ec_.gpe, false);
    ec_masked_ = true;
}

void Events::resume() {
    (void)take_hardware();
    for (const Block& b : f_.gpe) {
        for (uint32_t i = 0; i < b.len / 2; ++i) write(b, b.len / 2 + i, 1, 0), write(b, i, 1, 0xFF);
    }
    for (const Gpe& g : gpes_) set_gpe(g.number, true);
    const uint32_t on = (f_.fixed_power_button() ? kPowerButton : 0) | (f_.fixed_sleep_button() ? kSleepButton : 0);
    for (const Block& b : f_.pm1_event) {
        if (!b.len) continue;
        write(b, 0, 2, kPowerButton | kSleepButton);
        write(b, b.len / 2, 2, on);
    }
    if (ec_masked_) {
        ec_masked_ = false;
        queries(); // the status clear above may have consumed the EC edge
    }
}

bool Events::fixed() {
    uint32_t hit = 0;
    for (const Block& b : f_.pm1_event) {
        if (!b.len) continue;
        const uint32_t s = read(b, 0, 2) & read(b, b.len / 2, 2);
        if (s) write(b, 0, 2, s); // writing a 1 clears it
        hit |= s;
    }
    if (hit & kPowerButton) button_(m_.ctx, Button::kPower);
    if (hit & kSleepButton) button_(m_.ctx, Button::kSleep);
    return hit;
}

void Events::queries() {
    for (uint32_t i = 0; i < kRounds && ec_.pending(m_); ++i) {
        const uint8_t q = ec_.query(m_);
        if (!q) break;
        const char name[5] = {'_', 'Q', "0123456789ABCDEF"[q >> 4], "0123456789ABCDEF"[q & 15], 0};
        if (Node* const n = a_.child(ec_.node, name)) {
            (void)a_.eval(n);
            if (after_query) after_query(q, a_.error());
        }
    }
}

void Events::run(const Gpe& g) {
    const Block* b = nullptr;
    uint32_t bit = 0;
    if (!locate(g.number, &b, &bit)) return;
    const uint32_t m = 1u << (bit & 7);
    set_gpe(g.number, false);
    if (g.edge) write(*b, bit / 8, 1, m);
    if (g.method) (void)a_.eval(g.method);
    else queries();
    if (!g.edge) write(*b, bit / 8, 1, m); // a level event stays until its cause is gone
    set_gpe(g.number, true);
}

void Events::handle() {
    for (uint32_t round = 0; round < kRounds; ++round) {
        bool any = fixed();
        for (const Gpe& g : gpes_) {
            const Block* b = nullptr;
            uint32_t bit = 0;
            if (!locate(g.number, &b, &bit)) continue;
            const uint32_t on = read(*b, bit / 8, 1) & read(*b, b->len / 2 + bit / 8, 1);
            if (on >> (bit & 7) & 1) run(g), any = true;
        }
        if (!any) return;
    }
}

} // namespace acpi
