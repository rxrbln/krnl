// CPU sensor zones from per-CPU topology: logical dies with one representative CPU per core
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/hwreg.h"

namespace hwmon::cpu {

using Alloc = void* (*)(size_t bytes);

struct CoreRef {
    uint32_t core_id;
    uint32_t cpu;     // lowest online CPU of the core (thread siblings share the sensor)
};

struct Zone {
    uint32_t logical_id; // topology_logical_die_id(): rank of the die among present dies
    uint32_t package;
    uint32_t die;
    uint32_t cpu;        // lowest online CPU of the zone, reads the package sensor
    CoreRef* cores;
    uint32_t ncores;
};

struct Zones {
    Zone*    zone = nullptr;
    uint32_t count = 0;
};

// Groups CPUs into zones (one per die) and cores; one allocation, sized by the CPU list.
inline bool build_zones(const abi::CpuTopo* cpus, size_t n, Alloc alloc, Zones* out) {
    *out = Zones{};
    if (n == 0) return false;
    size_t ndies = 0;
    for (size_t i = 0; i < n; ++i) {
        bool first = true;
        for (size_t j = 0; j < i && first; ++j) first = cpus[j].die != cpus[i].die;
        ndies += first ? 1u : 0u;
    }
    auto* zones = static_cast<Zone*>(alloc(ndies * sizeof(Zone) + n * sizeof(CoreRef)));
    if (!zones) return false;
    CoreRef* pool = reinterpret_cast<CoreRef*>(zones + ndies);
    // Zones in ascending die id order, the logical id is the rank.
    uint32_t last = 0;
    for (size_t z = 0; z < ndies; ++z) {
        bool have = false;
        uint32_t best = 0;
        for (size_t i = 0; i < n; ++i) {
            const uint32_t d = cpus[i].die;
            if ((z == 0 || d > last) && (!have || d < best)) {
                best = d;
                have = true;
            }
        }
        last = best;
        Zone& zn = zones[z];
        zn = Zone{static_cast<uint32_t>(z), 0, best, ~0u, pool, 0};
        for (size_t i = 0; i < n; ++i) {
            if (cpus[i].die != best) continue;
            zn.package = cpus[i].package;
            if (cpus[i].cpu < zn.cpu) zn.cpu = cpus[i].cpu;
            uint32_t k = 0;
            while (k < zn.ncores && zn.cores[k].core_id != cpus[i].core) ++k;
            if (k == zn.ncores) zn.cores[zn.ncores++] = CoreRef{cpus[i].core, cpus[i].cpu};
            else if (cpus[i].cpu < zn.cores[k].cpu) zn.cores[k].cpu = cpus[i].cpu;
        }
        for (uint32_t a = 1; a < zn.ncores; ++a) {
            const CoreRef c = zn.cores[a];
            uint32_t b = a;
            for (; b > 0 && zn.cores[b - 1].core_id > c.core_id; --b) zn.cores[b] = zn.cores[b - 1];
            zn.cores[b] = c;
        }
        pool += zn.ncores;
    }
    out->zone = zones;
    out->count = static_cast<uint32_t>(ndies);
    return true;
}

} // namespace hwmon::cpu
