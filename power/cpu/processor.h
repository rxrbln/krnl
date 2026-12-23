// The processors of the ACPI namespace and what the firmware is told about the OS
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "user/common/cpu_topology.h"
#include "acpi/client/client.h"

namespace power {

using usr::read_topology;

struct Processor {
    static constexpr uint32_t kUnknown = ~0u;
    uint32_t cpu = kUnknown; // number in the kernel, also kUnknown for one that is not there
    uint32_t package = 0;
    uint32_t path = 0;       // offset in Processors::names
};

struct Processors {
    usr::Vec<Processor> list;
    usr::Vec<char> names;

    const char* path(const Processor& p) const { return names.data() + p.path; }
    bool load(abi::IoRing& ring, acpi::Client& acpi);
    // The firmware shows _CST, _PSS and _CPC according to this, so it comes before they are read.
    void announce(acpi::Client& acpi, bool perf_msrs, bool hwp) const;
};

} // namespace power
