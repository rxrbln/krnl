// Apple cluster membership and non-turbo operating points from the boot tree
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/apple_cpufreq.h"
#include "common/cpu_topology.h"
#include "common/read_all.h"
#include "power/cpu/cluster_poll.h"

namespace apple {

struct Domain {
    uint64_t members = 0;
    uint32_t khz[32]{};
    uint32_t highest = 0;
    bool automatic = false;

    void update(ClusterDvfs& dvfs, power::ClusterPoll& poll) {
        if (!automatic || dvfs.busy()) return;
        const uint8_t current = dvfs.current_pstate();
        const uint8_t target = dvfs.target_pstate();
        if (!khz[current]) return;
        uint32_t want;
        if (!poll.demand(members, khz[current], highest, want)) return;
        // P-state numbers need not be consecutive or ordered by frequency.
        uint8_t best = 0;
        for (uint8_t i = 1; i < 32; ++i)
            if (khz[i] && khz[i] >= want && (!best || khz[i] < khz[best])) best = i;
        // Respect hardware limiting the current state below its target.
        if (!best || best == target || (current != target && khz[best] > khz[current])) return;
        if (!dvfs.set_pstate(best)) automatic = false;
    }
};

// Directory listings contain NUL-separated names, with '/' on children.
// Boolean properties (notably turbo-mode) have no data to read.
class DomainTree {
    abi::IoRing& ring_;
    using Text = usr::Vec<char>;
    Text path_;

    bool read(const char* dir, const char* name, Text& data) {
        path_.clear();
        return path_.fmt("%s%s", dir, name) && path_.push(0) && usr::read_all(ring_, path_.data(), data) && !data.failed();
    }

    uint64_t number(const char* dir, const char* name, bool wide = false) {
        Text v;
        if (!read(dir, name, v)) return 0;
        const auto* p = reinterpret_cast<const uint8_t*>(v.data());
        if (wide && v.size() == 9) return abi::rd_be64(p);
        return v.size() == 5 ? abi::rd_be32(p) : 0;
    }

    static bool has(const Text& names, const char* key) {
        for (const char* p = names.data(); p < names.end(); p += usr::cstr_len(p) + 1)
            if (usr::str_eq(p, key)) return true;
        return false;
    }

    template <class F> bool children(const char* dir, F visit) {
        Text names;
        if (!read(dir, "", names)) return false;
        for (const char* p = names.data(); p < names.end(); p += usr::cstr_len(p) + 1) {
            if (!*p || p[usr::cstr_len(p) - 1] != '/') continue;
            Text child;
            if (!child.fmt("%s%s", dir, p) || !child.push(0) || !visit(child.data())) return false;
        }
        return true;
    }

    bool points(const char* table, uint8_t max_ps, Domain& out) {
        Text kind;
        if (!read(table, "compatible", kind) || !usr::str_eq(kind.data(), "operating-points-v2")) return false;
        unsigned count = 0;
        return children(table, [&](const char* opp) {
            Text props, status;
            if (!read(opp, "", props)) return false;
            if (has(props, "turbo-mode") || has(props, "opp-suspend") || has(props, "opp-supported-hw")) return true;
            if (has(props, "status") && (!read(opp, "status", status) ||
                (!usr::str_eq(status.data(), "okay") && !usr::str_eq(status.data(), "ok")))) return true;
            const uint64_t ps = number(opp, "opp-level"), hz = number(opp, "opp-hz", true);
            if (!ps || ps > max_ps || out.khz[ps] || hz < 1000 || hz / 1000 > UINT32_MAX) return false;
            out.khz[ps] = static_cast<uint32_t>(hz / 1000);
            if (out.highest < out.khz[ps]) out.highest = out.khz[ps];
            ++count;
            return true;
        }) && count >= 2;
    }

public:
    explicit DomainTree(abi::IoRing& ring) : ring_(ring) {}

    // Match logical CPU numbers by MPIDR, never by device enumeration order.
    bool discover(uint32_t phandle, const usr::Vec<abi::CpuTopo>& topo, uint8_t max_ps, Domain& out) {
        if (!phandle) return false;
        Domain d;
        uint32_t table = 0;
        if (!children("/dev/dt/cpus/", [&](const char* cpu) {
            if (number(cpu, "performance-domains") != phandle) return true;
            Text reg;
            if (!read(cpu, "reg", reg) || (reg.size() != 9 && reg.size() != 5)) return false;
            const auto* p = reinterpret_cast<const uint8_t*>(reg.data());
            const uint64_t id = reg.size() == 9 ? abi::rd_be64(p) : abi::rd_be32(p);
            for (const auto& t : topo) {
                if (t.hw_id != id) continue;
                const uint32_t opp = number(cpu, "operating-points-v2");
                if (t.cpu >= 64 || !opp || (table && opp != table)) return false;
                table = opp;
                d.members |= uint64_t{1} << t.cpu;
            }
            return true;
        }) || !d.members) return false;
        if (!children("/dev/dt/", [&](const char* node) {
            return number(node, "phandle") != table || points(node, max_ps, d);
        }) || !d.highest) return false;
        d.automatic = true;
        out = d;
        return true;
    }
};

} // namespace apple
