// ACPI events: fixed buttons, general purpose events and embedded controller queries
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "acpi/core/device.h"
#include "acpi/core/ec.h"
#include "acpi/core/fadt.h"

namespace acpi {

class Events {
public:
    enum class Button : uint8_t { kPower, kSleep };

    Events(Aml& a, const Machine& m, const Fadt& f, const Ec& ec, void (*button)(void* ctx, Button b))
        : a_(a), m_(m), f_(f), ec_(ec), button_(button) {}

    bool take_hardware(); // from the firmware: the OS gets the events from here on
    void (*after_query)(uint8_t query, const char* error) = nullptr;
    bool enable();        // finds the handlers and turns their events on
    bool can_check() const;
    bool check_enables(bool repair);
    void suspend();       // mask runtime-only EC notifications for S3
    void resume();        // re-enables GPEs and fixed button events after S3 wake
    void handle();        // after an SCI: everything that is pending
    uint32_t count() const { return static_cast<uint32_t>(gpes_.size()); }

private:
    struct Gpe {
        uint32_t number;
        Node* method; // null for the embedded controller
        bool edge;
    };

    uint32_t read(const Block& b, uint32_t at, uint32_t bytes);
    void write(const Block& b, uint32_t at, uint32_t bytes, uint32_t v);
    bool locate(uint32_t number, const Block** b, uint32_t* bit) const;
    void set_gpe(uint32_t number, bool on);
    bool fixed();
    void run(const Gpe& g);
    void queries();

    Aml& a_;
    const Machine& m_;
    const Fadt& f_;
    const Ec& ec_;
    void (*button_)(void* ctx, Button b);
    usr::Vec<Gpe> gpes_;
    bool ec_wakes_s3_ = false, ec_masked_ = false;
};

} // namespace acpi
