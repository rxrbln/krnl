// Registers that _CPC, _PCT and the PCCT describe: fields in memory, I/O ports, MSRs and platform channels (PCC)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "acpi/client/value.h"

namespace power {

struct Register {
    uint8_t space = 0, width = 0, offset = 0;
    uint8_t access = 0; // size code; the number of the subspace for PCC
    uint64_t addr = 0;
    bool present() const { return width != 0; }
    bool pcc() const;
};

bool parse_register(const acpi::Reader::Item& i, Register& out);

// The machine, or its model in the host test. Units have 1, 2, 4 or 8 bytes.
struct Access {
    void* ctx = nullptr;
    bool (*unit)(void* ctx, uint32_t cpu, uint8_t space, uint64_t addr, uint32_t bytes, bool write, uint64_t* v) = nullptr;
    void (*sleep_us)(void* ctx, uint64_t us) = nullptr;
    uint64_t (*now_us)(void* ctx) = nullptr;
    void (*clock_scale)(void* ctx, uint32_t new_mhz, uint32_t nominal_mhz) = nullptr;
};

class Registers {
public:
    explicit Registers(const Access& a) : a_(a) {}

    // Takes the channels of a PCCT; false when it is malformed.
    bool add_channels(const uint8_t* pcct, size_t len);
    size_t channels() const { return pcc_.size(); }

    // A PCC read takes values from the last refresh. PCC writes reach the platform with commit().
    bool read(uint32_t cpu, const Register& r, uint64_t& v);
    bool write(uint32_t cpu, const Register& r, uint64_t v);
    bool commit();
    void refresh();
    // The time between two commits that the platform asks for.
    uint64_t interval_us(const Register& r) const;
    const Access& machine() const { return a_; }

private:
    struct Channel {
        uint64_t base = 0, len = 0;
        Register doorbell;
        uint64_t preserve = 0, ring = 0;
        uint32_t latency_us = 0, per_minute = 0, turnaround_us = 0;
        uint64_t done_at = 0, minute_at = 0;
        uint32_t sent = 0; // commands since minute_at, 0 before the first one
        bool usable = false, owned = false;
        bool filled = false, fresh = false, dirty = false; // the registers: read once, since refresh(), to be written
    };

    bool field(uint32_t cpu, const Register& r, bool write, uint64_t& v);
    bool raw(uint64_t addr, uint32_t bytes, bool write, uint64_t& v);
    bool own(Channel& c, uint64_t& status);
    bool ready(Channel& c);
    bool fill(Channel& c);
    bool command(Channel& c, uint16_t cmd);
    Channel* channel(const Register& r);

    Access a_;
    usr::Vec<Channel> pcc_;
};

} // namespace power
