// Idle states that the firmware describes for the processors
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "power/cpu/idle.h"
#include "abi/cpuidle.h"
#include "acpi/core/device.h"

namespace power {

namespace {

using acpi::Reader;
using Item = acpi::Reader::Item;
using Spec = abi::IdleStateSpec;

// How the state is entered; false for HLT and what this kernel has no way for.
bool entry(const Item& reg, Spec& s) {
    bool ok = false;
    if (reg.type != abi::kAcpiBuffer) return false;
    (void)acpi::each_resource(reg.data, reg.len, [&](const acpi::Resource& r) {
        if (r.kind != acpi::Resource::Kind::kRegister) return;
        s.arg = static_cast<uint32_t>(r.base);
        if (r.space == acpi::kSystemIo) s.method = Spec::kIoPort, ok = r.base != 0;
#if defined(__aarch64__)
        else if (r.space == acpi::kFixedHardware) s.method = Spec::kPsci, ok = true;
#else
        else if (r.space == acpi::kFixedHardware) s.method = Spec::kMwait, ok = r.offset == 2; // class 1 is HLT
#endif
    });
    return ok;
}

void add(abi::IoRing& ring, int32_t fd, const Spec& s, IdleCount& n) {
    const auto write = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(&s), sizeof(s), 0, 6);
    n.record(s, usr::ring_call(ring, write) == sizeof(s));
}

uint32_t micro(uint64_t v) { return v < 1'000'000 ? static_cast<uint32_t>(v) : 1'000'000; }

// Package(count, Package(register, type, latency, power)...)
IdleCount from_cst(abi::IoRing& ring, acpi::Client& a, const char* cpu, int32_t fd) {
    if (a.eval(cpu, "_CST") != 0) return {};
    Reader r = a.reply();
    Item all, state, reg;
    uint64_t count = 0, type = 0, latency = 0, power = 0;
    IdleCount added;
    if (!r.next(all) || all.type != abi::kAcpiPackage || !r.next_int(count)) return added;
    for (uint32_t i = 1; i < all.len && r.next(state) && state.type == abi::kAcpiPackage && state.len >= 4; ++i) {
        if (!r.next(reg) || !r.skip(reg) || !r.next_int(type) || !r.next_int(latency) || !r.next_int(power)) break;
        Item rest;
        for (uint32_t k = 4; k < state.len; ++k) if (!r.next(rest) || !r.skip(rest)) return added;
        Spec s{{'C', static_cast<char>('0' + type % 10)}, micro(latency), micro(latency * 2), 0, 0, true};
        if (type >= 2 && entry(reg, s)) add(ring, fd, s, added);
    }
    return added;
}

// Package(revision, level, count, Package(residency, latency, flags, lost context, counter frequency, parent, entry, ..)...)
IdleCount from_lpi(abi::IoRing& ring, acpi::Client& a, const char* cpu, int32_t fd) {
    if (a.eval(cpu, "_LPI") != 0) return {};
    Reader r = a.reply();
    Item all, state, reg;
    uint64_t revision = 0, level = 0, count = 0;
    IdleCount added;
    if (!r.next(all) || all.type != abi::kAcpiPackage || !r.next_int(revision) || !r.next_int(level) || !r.next_int(count)) return added;
    for (uint32_t i = 3; i < all.len && r.next(state) && state.type == abi::kAcpiPackage && state.len >= 7; ++i) {
        uint64_t v[6]{};
        for (uint64_t& x : v) if (!r.next_int(x)) return added;
        Item rest;
        if (!r.next(reg) || !r.skip(reg)) break;
        for (uint32_t k = 7; k < state.len; ++k) if (!r.next(rest) || !r.skip(rest)) return added;
        Spec s{{'L', 'P', 'I', static_cast<char>('0' + (i - 2) % 10)}, micro(v[1]), micro(v[0]), 0, 0, v[3] != 0};
        if ((v[2] & 1) && entry(reg, s)) add(ring, fd, s, added);
    }
    return added;
}

} // namespace

IdleCount add_firmware_idle_states(abi::IoRing& ring, acpi::Client& acpi, const Processors& processors) {
    const int32_t fd = usr::p9_open(ring, "/proc/cpuidle", abi::kOpenWrite);
    IdleCount added;
    if (fd < 0) return added;
    for (const Processor& p : processors.list) { // the kernel uses one set of states for all CPUs
        if (!added.found) added = from_cst(ring, acpi, processors.path(p), fd);
        if (!added.found) added = from_lpi(ring, acpi, processors.path(p), fd);
    }
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 7));
    return added;
}

} // namespace power
